"""Run a configured UR workcell episode and write observations to MCAP."""

import argparse
import hashlib
import json
import math
import os
import re
import struct
import zlib
from collections.abc import Iterator
from dataclasses import dataclass
from datetime import date
from decimal import ROUND_HALF_UP, Decimal
from pathlib import Path
from typing import BinaryIO, Self
from uuid import uuid4

import motrixsim as mx
import numpy as np
import numpy.typing as npt
import yaml
from mcap.reader import make_reader
from mcap.writer import Writer
from motrixsim.render import RenderApp

from scripts.control_ur10e import (
    RNEA_METHOD,
    ROBOT_IDS,
    TORQUE_CONTROL_TIMESTEP_S,
    RobotId,
    build_gravity_compensation_chains,
    read_joint_state,
    set_gripper_position,
)
from scripts.ur_controller import (
    JointReference,
    URWorkcellStepper,
    create_ur_controllers,
)
from scripts.view_ur_workcell_preview import (
    SCENE_PATH,
    build_workcell,
    distort_camera_image,
    entity_map,
    inverse_brown_conrady_map,
    mapping,
    numeric_value,
    overscan_fovy_deg,
    vector2_int,
)
from tasks.turn_light_switch.view_scene import (
    build_scene as build_turn_light_switch_scene,
)

ROOT = Path(__file__).resolve().parents[1]
STATE_JOINTS = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)
GRIPPER_STATE_JOINTS = (
    "ur10e_gemini336_wrist_robotiq_right_driver_joint",
    "ur10e_gemini336_wrist_robotiq_left_driver_joint",
)
UR3E_CAMERA_ID = "ur3e_gemini336_sim_camera"
UR10E_CAMERA_ID = "ur10e_gemini336_sim_camera"
UR3E_RENDER_CAMERA_SUFFIX = "ur3e_gemini336_camera_C"
UR10E_RENDER_CAMERA_SUFFIX = "ur10e_gemini336_camera_C"
ACTION_SCHEMA = b"""{
  "type": "object",
  "required": ["schema_version", "robot_id", "command_sequence", "accepted_at_sim_time_ns", "step_index", "command"],
  "properties": {
    "schema_version": {"const": "ursim.action.v1"},
    "robot_id": {"type": "string"},
    "command_sequence": {"type": "integer", "minimum": 0},
    "accepted_at_sim_time_ns": {"type": "integer", "minimum": 0},
    "step_index": {"type": "integer", "minimum": 0},
    "command": {"type": "object"}
  }
}"""
STATE_SCHEMA = b"""{
  "type": "object",
  "required": ["schema_version", "robot_id", "sample_sequence", "sim_time_ns", "step_index", "joint_names", "joint_position_rad", "joint_velocity_rad_s"],
  "properties": {
    "schema_version": {"const": "ursim.robot_state.v1"},
    "robot_id": {"type": "string"},
    "sample_sequence": {"type": "integer", "minimum": 0},
    "sim_time_ns": {"type": "integer", "minimum": 0},
    "step_index": {"type": "integer", "minimum": 0},
    "joint_names": {"type": "array", "items": {"type": "string"}},
    "joint_position_rad": {"type": "array", "items": {"type": "number"}},
    "joint_velocity_rad_s": {"type": "array", "items": {"type": "number"}}
  }
}"""
CAMERA_INFO_SCHEMA = b"""{
  "type": "object",
  "required": ["schema_version", "entity_id", "resolution_px", "projection", "image_encoding"],
  "properties": {
    "schema_version": {"const": "ursim.camera_info.v1"},
    "entity_id": {"type": "string"},
    "resolution_px": {"type": "array", "items": {"type": "integer"}, "minItems": 2, "maxItems": 2},
    "projection": {"type": "object"},
    "image_encoding": {"const": "image/png"}
  }
}"""
IMAGE_SCHEMA = b"""{
  "type": "object",
  "required": ["schema_version", "entity_id", "frame_sequence", "sim_time_ns", "step_index", "width", "height", "pixel_format"],
  "properties": {
    "schema_version": {"const": "ursim.image_frame.v1"},
    "entity_id": {"type": "string"},
    "frame_sequence": {"type": "integer", "minimum": 0},
    "sim_time_ns": {"type": "integer", "minimum": 0},
    "step_index": {"type": "integer", "minimum": 0},
    "width": {"type": "integer", "minimum": 1},
    "height": {"type": "integer", "minimum": 1},
    "pixel_format": {"const": "rgb8"}
  }
}"""
TORQUE_SCHEMA = b"""{
  "type": "object",
  "required": ["schema_version", "robot_id", "step_index", "sim_time_ns", "joint_names", "feedforward_torque_nm", "feedback_torque_nm", "requested_torque_nm", "applied_torque_nm", "saturated"],
  "properties": {
    "schema_version": {"const": "ursim.joint_torque.v1"},
    "robot_id": {"type": "string"},
    "step_index": {"type": "integer", "minimum": 0},
    "sim_time_ns": {"type": "integer", "minimum": 0},
    "joint_names": {"type": "array", "items": {"type": "string"}},
    "feedforward_torque_nm": {"type": "array", "items": {"type": "number"}},
    "feedback_torque_nm": {"type": "array", "items": {"type": "number"}},
    "requested_torque_nm": {"type": "array", "items": {"type": "number"}},
    "applied_torque_nm": {"type": "array", "items": {"type": "number"}},
    "saturated": {"type": "array", "items": {"type": "boolean"}}
  }
}"""


class _McapEpisodeWriter:
    """Internal MCAP session used by the public episode writer API."""

    def __init__(self, final_path: Path) -> None:
        self.final_path = final_path
        self.final_path.parent.mkdir(parents=True, exist_ok=True)
        self.partial_path = self.final_path.with_name(
            f".{self.final_path.name}.partial"
        )
        self._stream: BinaryIO = self.partial_path.open("wb")
        self._writer = Writer(self._stream)
        self._writer.start(profile="ursim", library="ursim/0.1.0")
        self._finished = False
        self._closed = False

    def __enter__(self) -> Self:
        return self

    def __exit__(self, exc_type: object, exc_value: object, traceback: object) -> None:
        if exc_type is None:
            self.finish()
        else:
            self.abort()

    def register_schema(self, name: str, encoding: str, data: bytes) -> int:
        return self._writer.register_schema(name=name, encoding=encoding, data=data)

    def register_json_channel(self, topic: str, name: str, schema: bytes) -> int:
        schema_id = self.register_schema(name, "jsonschema", schema)
        return self.register_channel(topic, "json", schema_id)

    def register_channel(
        self,
        topic: str,
        message_encoding: str,
        schema_id: int,
        metadata: dict[str, str] | None = None,
    ) -> int:
        return self._writer.register_channel(
            topic=topic,
            message_encoding=message_encoding,
            schema_id=schema_id,
            metadata={} if metadata is None else metadata,
        )

    def add_message(
        self,
        channel_id: int,
        log_time: int,
        data: bytes,
        publish_time: int | None = None,
        sequence: int = 0,
    ) -> None:
        self._writer.add_message(
            channel_id,
            log_time,
            data,
            log_time if publish_time is None else publish_time,
            sequence=sequence,
        )

    def add_metadata(self, name: str, data: dict[str, str]) -> None:
        self._writer.add_metadata(name=name, data=data)

    def finish(self) -> Path:
        if self._finished:
            return self.final_path
        try:
            self._writer.finish()
            self._stream.flush()
            os.fsync(self._stream.fileno())
        finally:
            self._stream.close()
            self._closed = True
        os.replace(self.partial_path, self.final_path)
        self._finished = True
        return self.final_path

    def abort(self) -> None:
        if not self._closed:
            self._stream.close()
            self._closed = True


def iter_mcap_messages(
    path: Path, topics: tuple[str, ...]
) -> Iterator[tuple[str, int, bytes]]:
    """Read topic, log time in nanoseconds, and payload from an existing episode."""
    with path.open("rb") as stream:
        for _, channel, message in make_reader(stream).iter_messages(topics=topics):
            yield channel.topic, message.log_time, message.data


def open_mcap_episode(final_path: Path) -> _McapEpisodeWriter:
    """Open an MCAP episode through the single shared writer interface."""
    return _McapEpisodeWriter(final_path)


COMPRESSED_IMAGE_SCHEMA = b"""std_msgs/Header header
string format
uint8[] data
================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
"""


@dataclass(frozen=True)
class ActionEvent:
    step_index: int
    robot_id: RobotId
    joint_target_rad: tuple[float, ...]
    joint_velocity_rad_s: tuple[float, ...]
    joint_acceleration_rad_s2: tuple[float, ...]
    gripper_command: int | None


@dataclass(frozen=True)
class CameraSpec:
    entity_id: str
    image_hz: float
    sample_steps: frozenset[int]
    width: int
    height: int
    render_camera_suffix: str
    fovy_deg: float
    camera_info: dict[str, object]
    remap_x: npt.NDArray[np.float64] | None = None
    remap_y: npt.NDArray[np.float64] | None = None
    source_fovy_deg: float | None = None


def require_mapping(value: object, label: str) -> dict[str, object]:
    return mapping(value, label)


def finite_positive(value: object, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{label} must be numeric")
    number = float(value)
    if not math.isfinite(number) or number <= 0.0:
        raise ValueError(f"{label} must be a finite positive number")
    return number


def parse_schedule_steps(
    rate_hz: float, timestep_s: Decimal, final_step: int
) -> frozenset[int]:
    rate = Decimal(str(rate_hz))
    timestep = timestep_s
    if rate * timestep > 1:
        raise ValueError("Sampling frequency cannot exceed the physics step frequency")
    scheduled: set[int] = set()
    sample_index = 0
    while True:
        target_step = int(
            (Decimal(sample_index) / (rate * timestep)).to_integral_value(
                rounding=ROUND_HALF_UP
            )
        )
        if target_step > final_step:
            break
        if target_step in scheduled:
            raise ValueError(
                "Sampling frequency maps multiple samples to one physics step"
            )
        scheduled.add(target_step)
        sample_index += 1
    return frozenset(scheduled)


def nearest_step_for_time(time_value: object, timestep_s: Decimal, label: str) -> int:
    if isinstance(time_value, bool) or not isinstance(time_value, (int, float)):
        raise TypeError(f"{label} must be numeric")
    time_s = Decimal(str(time_value))
    if not time_s.is_finite() or time_s < 0:
        raise ValueError(f"{label} must be finite and non-negative")
    steps = time_s / timestep_s
    nearest_step = steps.to_integral_value(rounding=ROUND_HALF_UP)
    return int(nearest_step)


def time_ns(step_index: int, timestep_s: Decimal) -> int:
    return int(
        (Decimal(step_index) * timestep_s * Decimal(1_000_000_000)).to_integral_value(
            rounding=ROUND_HALF_UP
        )
    )


def parse_actions(
    value: object,
    selected_robots: tuple[str, ...],
    action_steps: frozenset[int],
    timestep_s: Decimal,
    final_step: int,
) -> tuple[ActionEvent, ...]:
    if not isinstance(value, list):
        raise TypeError("actions must be a list of accepted robot commands")
    actions: list[ActionEvent] = []
    for index, raw_action in enumerate(value):
        action = require_mapping(raw_action, f"actions[{index}]")
        robot_id = action.get("robot_id")
        if not isinstance(robot_id, str) or robot_id not in ROBOT_IDS:
            raise ValueError("Action robot_id must be 'ur10e' or 'ur3e'")
        if robot_id not in selected_robots:
            raise ValueError(
                f"Action robot_id {robot_id!r} is not included in the robots selection"
            )
        step_index = nearest_step_for_time(
            action.get("accept_at_sim_time_s"),
            timestep_s,
            f"actions[{index}].accept_at_sim_time_s",
        )
        if step_index > final_step:
            raise ValueError(f"actions[{index}] falls after simulation.duration_s")
        if step_index not in action_steps:
            raise ValueError(
                f"actions[{index}] must fall on a configured action_hz sample step"
            )
        joint_targets = action.get("joint_target_rad")
        if (
            not isinstance(joint_targets, list)
            or len(joint_targets) != 6
            or any(
                isinstance(target, bool)
                or not isinstance(target, (int, float))
                or not math.isfinite(float(target))
                for target in joint_targets
            )
        ):
            raise ValueError(
                f"actions[{index}].joint_target_rad must contain six finite numbers"
            )
        raw_velocities = action.get("joint_velocity_rad_s", [0.0] * 6)
        if (
            not isinstance(raw_velocities, list)
            or len(raw_velocities) != 6
            or any(
                isinstance(velocity, bool)
                or not isinstance(velocity, (int, float))
                or not math.isfinite(float(velocity))
                for velocity in raw_velocities
            )
        ):
            raise ValueError(
                f"actions[{index}].joint_velocity_rad_s must contain six finite numbers"
            )
        raw_accelerations = action.get("joint_acceleration_rad_s2", [0.0] * 6)
        if (
            not isinstance(raw_accelerations, list)
            or len(raw_accelerations) != 6
            or any(
                isinstance(acceleration, bool)
                or not isinstance(acceleration, (int, float))
                or not math.isfinite(float(acceleration))
                for acceleration in raw_accelerations
            )
        ):
            raise ValueError(
                f"actions[{index}].joint_acceleration_rad_s2 must contain six finite numbers"
            )
        if "joint_feedforward_torque_nm" in action:
            raise ValueError(
                f"actions[{index}].joint_feedforward_torque_nm is no longer supported"
            )
        raw_gripper_command = action.get("gripper_command")
        if robot_id == "ur10e":
            if isinstance(raw_gripper_command, bool) or not isinstance(
                raw_gripper_command, int
            ):
                raise TypeError(f"actions[{index}].gripper_command must be an integer")
            if not 0 <= raw_gripper_command <= 255:
                raise ValueError(
                    f"actions[{index}].gripper_command must be between 0 and 255"
                )
            gripper_command: int | None = raw_gripper_command
        else:
            if "gripper_command" in action:
                raise ValueError(
                    f"actions[{index}].gripper_command is only valid for UR10e"
                )
            gripper_command = None
        actions.append(
            ActionEvent(
                step_index=step_index,
                robot_id=robot_id,
                joint_target_rad=tuple(float(target) for target in joint_targets),
                joint_velocity_rad_s=tuple(
                    float(velocity) for velocity in raw_velocities
                ),
                joint_acceleration_rad_s2=tuple(
                    float(acceleration) for acceleration in raw_accelerations
                ),
                gripper_command=gripper_command,
            )
        )
    actions.sort(key=lambda event: event.step_index)
    if len({(event.step_index, event.robot_id) for event in actions}) != len(actions):
        raise ValueError(
            "Only one action per robot may be accepted at each simulation step"
        )
    return tuple(actions)


def load_scene_config() -> tuple[dict[str, object], dict[str, dict[str, object]]]:
    raw = yaml.safe_load(SCENE_PATH.read_text())
    scene = require_mapping(raw, "scene")
    return scene, entity_map(scene)


def parse_cameras(
    value: object,
    entities: dict[str, dict[str, object]],
    selected_robots: tuple[str, ...],
    timestep_s: Decimal,
    final_step: int,
) -> tuple[CameraSpec, ...]:
    if not isinstance(value, list):
        raise TypeError(
            "cameras must be a list; use an empty list to disable image recording"
        )
    specs: list[CameraSpec] = []
    seen: set[str] = set()
    for index, raw_camera in enumerate(value):
        camera = require_mapping(raw_camera, f"cameras[{index}]")
        entity_id = camera.get("entity_id")
        if entity_id not in {UR3E_CAMERA_ID, UR10E_CAMERA_ID}:
            raise ValueError(f"Unsupported recording camera entity_id: {entity_id!r}")
        if entity_id in seen:
            raise ValueError(f"Camera {entity_id} is configured more than once")
        seen.add(entity_id)
        if entity_id not in entities:
            raise ValueError(
                f"Camera entity {entity_id} is missing from the workcell scene"
            )
        rate_hz = finite_positive(camera.get("image_hz"), f"cameras[{index}].image_hz")
        sample_steps = parse_schedule_steps(rate_hz, timestep_s, final_step)

        if entity_id in {UR3E_CAMERA_ID, UR10E_CAMERA_ID}:
            scene_camera = entities[entity_id]
            width, height = vector2_int(
                scene_camera.get("resolution_px"), f"{entity_id}.resolution_px"
            )
            intrinsics_raw = require_mapping(
                scene_camera.get("intrinsics_px"), f"{entity_id}.intrinsics_px"
            )
            intrinsics = tuple(
                numeric_value(
                    intrinsics_raw.get(key), f"{entity_id}.intrinsics_px.{key}"
                )
                for key in ("fx", "fy", "cx", "cy")
            )
            distortion = require_mapping(
                scene_camera.get("distortion"), f"{entity_id}.distortion"
            )
            if distortion.get("model") != "BROWN_CONRADY":
                raise ValueError(f"{entity_id} requires BROWN_CONRADY distortion")
            coefficients_raw = distortion.get("coefficients")
            if (
                not isinstance(coefficients_raw, list)
                or len(coefficients_raw) != 5
                or any(
                    isinstance(item, bool) or not isinstance(item, (int, float))
                    for item in coefficients_raw
                )
            ):
                raise ValueError(
                    f"{entity_id} distortion.coefficients must contain five numbers"
                )
            coefficients = tuple(float(item) for item in coefficients_raw)
            remap_x, remap_y = inverse_brown_conrady_map(
                width,
                height,
                (
                    float(intrinsics[0]),
                    float(intrinsics[1]),
                    float(intrinsics[2]),
                    float(intrinsics[3]),
                ),
                (
                    coefficients[0],
                    coefficients[1],
                    coefficients[2],
                    coefficients[3],
                    coefficients[4],
                ),
            )
            fovy_deg = overscan_fovy_deg(width, height, remap_x, remap_y)
            projection = {
                "model": "brown_conrady_distorted_pinhole",
                "intrinsics_px": intrinsics_raw,
                "distortion": distortion,
                "source_fovy_deg": fovy_deg,
            }
            render_camera_suffix = (
                UR3E_RENDER_CAMERA_SUFFIX
                if entity_id == UR3E_CAMERA_ID
                else UR10E_RENDER_CAMERA_SUFFIX
            )
            specs.append(
                CameraSpec(
                    entity_id=entity_id,
                    image_hz=rate_hz,
                    sample_steps=sample_steps,
                    width=width,
                    height=height,
                    render_camera_suffix=render_camera_suffix,
                    fovy_deg=fovy_deg,
                    camera_info={
                        "schema_version": "ursim.camera_info.v1",
                        "entity_id": entity_id,
                        "resolution_px": [width, height],
                        "projection": projection,
                        "image_encoding": "image/png",
                    },
                    remap_x=remap_x,
                    remap_y=remap_y,
                    source_fovy_deg=fovy_deg,
                )
            )
            continue
    return tuple(specs)


def parse_config(
    path: Path,
) -> tuple[
    dict[str, object],
    Path,
    Decimal,
    int,
    float,
    float,
    tuple[str, ...],
    frozenset[int],
    frozenset[int],
    tuple[ActionEvent, ...],
    tuple[CameraSpec, ...],
]:
    config_path = path if path.is_absolute() else ROOT / path
    config = require_mapping(
        yaml.safe_load(config_path.read_text()), "recording config"
    )
    if config.get("schema") != "ursim.dataset_recording.v1":
        raise ValueError("recording config schema must be ursim.dataset_recording.v1")
    if "record_torque" in config and not isinstance(config["record_torque"], bool):
        raise TypeError("record_torque must be a boolean when provided")
    task = config.get("task")
    if not isinstance(task, str) or not re.fullmatch(
        r"[A-Za-z0-9][A-Za-z0-9_-]*", task
    ):
        raise ValueError("task must be a safe output directory name")
    scene_value = config.get("scene")
    if not isinstance(scene_value, str):
        raise TypeError(
            "scene must be the relative path to the workcell scene manifest"
        )
    scene_path = (ROOT / scene_value).resolve()
    light_switch_scene_path = (ROOT / "tasks/turn_light_switch/scene.yaml").resolve()
    if scene_path not in {SCENE_PATH.resolve(), light_switch_scene_path}:
        raise ValueError(
            "This recorder supports the UR workcell and turn_light_switch task scenes"
        )
    if scene_path == light_switch_scene_path and task != "turn_light_switch":
        raise ValueError("The turn_light_switch scene requires task: turn_light_switch")

    simulation = require_mapping(config.get("simulation"), "simulation")
    timestep_s = Decimal(
        str(finite_positive(simulation.get("timestep_s"), "simulation.timestep_s"))
    )
    if timestep_s != Decimal(str(TORQUE_CONTROL_TIMESTEP_S)):
        raise ValueError(
            "simulation.timestep_s must be 0.002 s for the validated UR joint controller"
        )
    duration_s = Decimal(
        str(finite_positive(simulation.get("duration_s"), "simulation.duration_s"))
    )
    step_count_decimal = duration_s / timestep_s
    step_count = step_count_decimal.to_integral_value(rounding=ROUND_HALF_UP)
    if abs(step_count_decimal - step_count) > Decimal("1e-9"):
        raise ValueError(
            "simulation.duration_s must be an integer multiple of timestep_s"
        )
    final_step = int(step_count)
    raw_robots = config.get("robots")
    if (
        not isinstance(raw_robots, list)
        or not raw_robots
        or any(
            not isinstance(robot_id, str) or robot_id not in {"ur10e", "ur3e"}
            for robot_id in raw_robots
        )
    ):
        raise ValueError("robots must be a non-empty list containing ur10e and/or ur3e")
    if len(set(raw_robots)) != len(raw_robots):
        raise ValueError("robots cannot contain duplicate IDs")
    selected_robots = tuple(str(robot_id) for robot_id in raw_robots)
    state_hz = finite_positive(config.get("robot_state_hz"), "robot_state_hz")
    action_hz = finite_positive(config.get("action_hz"), "action_hz")
    action_steps = parse_schedule_steps(action_hz, timestep_s, final_step)
    state_steps = parse_schedule_steps(state_hz, timestep_s, final_step)
    motion_file = config.get("motion_file")
    if motion_file is not None and "actions" in config:
        raise ValueError("recording config cannot contain both actions and motion_file")
    action_values = config.get("actions")
    if motion_file is not None:
        if not isinstance(motion_file, str):
            raise TypeError("motion_file must be a repository-relative YAML path")
        motion_path = (ROOT / motion_file).resolve()
        if ROOT not in motion_path.parents:
            raise ValueError("motion_file must resolve inside the repository")
        motion_config = require_mapping(
            yaml.safe_load(motion_path.read_text()), "motion file"
        )
        if motion_config.get("schema") != "ursim.motion.v1":
            raise ValueError("motion file schema must be ursim.motion.v1")
        action_values = motion_config.get("actions")
    actions = parse_actions(
        action_values, selected_robots, action_steps, timestep_s, final_step
    )
    _, entities = load_scene_config()
    cameras = parse_cameras(
        config.get("cameras"), entities, selected_robots, timestep_s, final_step
    )
    return (
        config,
        scene_path,
        timestep_s,
        final_step,
        state_hz,
        action_hz,
        selected_robots,
        state_steps,
        action_steps,
        actions,
        cameras,
    )


def json_bytes(payload: dict[str, object]) -> bytes:
    return json.dumps(payload, allow_nan=False, separators=(",", ":")).encode("utf-8")


def png_chunk(tag: bytes, data: bytes) -> bytes:
    content = tag + data
    return (
        struct.pack(">I", len(data))
        + content
        + struct.pack(">I", zlib.crc32(content) & 0xFFFFFFFF)
    )


def encode_rgb_png(pixels: npt.NDArray[np.uint8]) -> bytes:
    if pixels.ndim != 3 or pixels.shape[2] != 3:
        raise ValueError("RGB PNG encoder requires an HxWx3 image")
    height, width, _ = pixels.shape
    scanlines = b"".join(b"\x00" + pixels[row].tobytes() for row in range(height))
    header = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return (
        b"\x89PNG\r\n\x1a\n"
        + png_chunk(b"IHDR", header)
        + png_chunk(b"IDAT", zlib.compress(scanlines))
        + png_chunk(b"IEND", b"")
    )


def encode_compressed_image_cdr(
    png_bytes: bytes, timestamp_ns: int, frame_id: str
) -> bytes:
    """Serialize a ROS 2 sensor_msgs/msg/CompressedImage with PNG data."""
    seconds, nanoseconds = divmod(timestamp_ns, 1_000_000_000)
    serialized = bytearray(b"\x00\x01\x00\x00")  # CDR little-endian encapsulation.
    serialized.extend(struct.pack("<iI", seconds, nanoseconds))

    def align_cdr(alignment: int) -> None:
        serialized.extend(b"\x00" * (-len(serialized) % alignment))

    def append_cdr_string(value: str) -> None:
        align_cdr(4)
        encoded = value.encode("utf-8") + b"\x00"
        serialized.extend(struct.pack("<I", len(encoded)))
        serialized.extend(encoded)

    append_cdr_string(frame_id)
    append_cdr_string("png")
    align_cdr(4)
    serialized.extend(struct.pack("<I", len(png_bytes)))
    serialized.extend(png_bytes)
    return bytes(serialized)


def require_joint(model: mx.SceneModel, joint_name: str) -> mx.msd.Joint:
    joint = model.get_joint(joint_name)
    if joint is None:
        raise ValueError(f"Missing robot state joint {joint_name}")
    return joint


def robot_state_payload(
    model: mx.SceneModel,
    data: mx.SceneData,
    robot_id: str,
    step_index: int,
    timestamp_ns: int,
    sample_sequence: int,
) -> dict[str, object]:
    joint_names = [f"{robot_id}_{joint_name}" for joint_name in STATE_JOINTS]
    joints = [require_joint(model, joint_name) for joint_name in joint_names]
    payload: dict[str, object] = {
        "schema_version": "ursim.robot_state.v1",
        "robot_id": robot_id,
        "sample_sequence": sample_sequence,
        "sim_time_ns": timestamp_ns,
        "step_index": step_index,
        "joint_names": list(STATE_JOINTS),
        "joint_position_rad": [float(joint.get_dof_pos(data)[0]) for joint in joints],
        "joint_velocity_rad_s": [float(joint.get_dof_vel(data)[0]) for joint in joints],
    }
    if robot_id == "ur10e":
        gripper_joints = [require_joint(model, name) for name in GRIPPER_STATE_JOINTS]
        payload["gripper"] = {
            "joint_names": [
                name.removeprefix("ur10e_gemini336_wrist_robotiq_")
                for name in GRIPPER_STATE_JOINTS
            ],
            "joint_position_rad": [
                float(joint.get_dof_pos(data)[0]) for joint in gripper_joints
            ],
            "joint_velocity_rad_s": [
                float(joint.get_dof_vel(data)[0]) for joint in gripper_joints
            ],
        }
    return payload


def camera_render(
    model: mx.SceneModel,
    data: mx.SceneData,
    render_app: RenderApp,
    spec: CameraSpec,
    step_index: int,
) -> bytes:
    matches = [
        camera
        for camera in model.cameras.cameras
        if camera.name.endswith(spec.render_camera_suffix)
    ]
    if len(matches) != 1:
        raise RuntimeError(
            f"Expected one render camera ending in {spec.render_camera_suffix!r}; found {len(matches)}"
        )
    camera = matches[0]
    camera.set_render_target("image", spec.width, spec.height)
    render_app.sync(data, wait=True)
    render_camera = render_app.get_camera(camera.index)
    if render_camera is None:
        raise RuntimeError(f"Render camera {camera.name} is unavailable")
    capture = render_camera.capture()
    for _ in range(10):
        render_app.sync(data, wait=True)
        if capture.state != "pending":
            break
    if capture.state != "done":
        raise RuntimeError(
            f"Camera {spec.entity_id} capture ended in state {capture.state} at step {step_index}"
        )
    image = capture.take_image()
    if image is None:
        raise RuntimeError(
            f"Camera {spec.entity_id} returned no image at step {step_index}"
        )
    pixels = np.asarray(image.pixels, dtype=np.uint8)
    if (
        pixels.shape[:2] != (spec.height, spec.width)
        or pixels.ndim != 3
        or pixels.shape[2] not in (3, 4)
    ):
        raise ValueError(
            f"Camera {spec.entity_id} returned unexpected image shape {pixels.shape}"
        )
    rgb = np.ascontiguousarray(pixels[:, :, :3])
    if (
        spec.remap_x is not None
        and spec.remap_y is not None
        and spec.source_fovy_deg is not None
    ):
        rgb = distort_camera_image(
            rgb, spec.remap_x, spec.remap_y, spec.source_fovy_deg
        )
    return encode_rgb_png(rgb)


def register_json_channel(
    writer: _McapEpisodeWriter, topic: str, name: str, schema: bytes
) -> int:
    return writer.register_json_channel(topic, name, schema)


def output_path(task: str) -> Path:
    directory = ROOT / "outputs" / task / date.today().isoformat()
    directory.mkdir(parents=True, exist_ok=True)
    episode_id = uuid4().hex
    return directory / f"{episode_id}.mcap"


def recording_config_snapshot(
    config_path: Path,
    raw_config: dict[str, object],
    scene_path: Path,
    timestep_s: Decimal,
    final_step: int,
    state_hz: float,
    action_hz: float,
    selected_robots: tuple[str, ...],
    actions: tuple[ActionEvent, ...],
    cameras: tuple[CameraSpec, ...],
) -> dict[str, object]:
    """Build the credential-free, fully resolved configuration stored per episode."""

    def source_record(path: Path) -> dict[str, str]:
        resolved = path.resolve()
        try:
            display_path = resolved.relative_to(ROOT).as_posix()
        except ValueError:
            display_path = resolved.name
        return {
            "path": display_path,
            "sha256": hashlib.sha256(resolved.read_bytes()).hexdigest(),
        }

    sources = [source_record(config_path)]
    motion_file = raw_config.get("motion_file")
    if isinstance(motion_file, str):
        sources.append(source_record((ROOT / motion_file).resolve()))
    sources.append(source_record(scene_path))
    scene_manifest = require_mapping(
        yaml.safe_load(scene_path.read_text(encoding="utf-8")), "scene"
    )
    base_scene = scene_manifest.get("base_scene")
    if isinstance(base_scene, str):
        sources.append(source_record((scene_path.parent / base_scene).resolve()))

    normalized_actions = [
        {
            "robot_id": action.robot_id,
            "accept_at_sim_time_s": str(timestep_s * action.step_index),
            "joint_target_rad": list(action.joint_target_rad),
            "joint_velocity_rad_s": list(action.joint_velocity_rad_s),
            "joint_acceleration_rad_s2": list(action.joint_acceleration_rad_s2),
            **(
                {"gripper_command": action.gripper_command}
                if action.gripper_command is not None
                else {}
            ),
        }
        for action in actions
    ]
    normalized_cameras = [
        spec.camera_info | {"image_hz": spec.image_hz} for spec in cameras
    ]
    effective_config = {
        "schema": "ursim.dataset_recording.v1",
        "task": raw_config["task"],
        "scene": str(scene_path.relative_to(ROOT)),
        "robots": list(selected_robots),
        "simulation": {
            "timestep_s": str(timestep_s),
            "duration_s": str(timestep_s * final_step),
        },
        "robot_state_hz": state_hz,
        "action_hz": action_hz,
        "record_torque": raw_config.get("record_torque", False),
        "actions": normalized_actions,
        "cameras": normalized_cameras,
    }
    return {
        "schema_version": "ursim.recording_config_snapshot.v1",
        "effective_config": effective_config,
        "sources": sources,
    }


def record_episode(config_path: Path) -> Path:
    (
        raw_config,
        scene_path,
        timestep_s,
        final_step,
        state_hz,
        action_hz,
        selected_robots,
        state_steps,
        action_steps,
        actions,
        camera_specs,
    ) = parse_config(config_path)
    task = str(raw_config["task"])
    resolved_config_path = (
        config_path if config_path.is_absolute() else ROOT / config_path
    )
    config_snapshot = recording_config_snapshot(
        resolved_config_path,
        raw_config,
        scene_path,
        timestep_s,
        final_step,
        state_hz,
        action_hz,
        selected_robots,
        actions,
        camera_specs,
    )
    config_snapshot_bytes = json_bytes(config_snapshot)
    ur3e_capture = next(
        (spec for spec in camera_specs if spec.entity_id == UR3E_CAMERA_ID), None
    )
    ur10e_capture = next(
        (spec for spec in camera_specs if spec.entity_id == UR10E_CAMERA_ID), None
    )
    camera_fovy_override_deg = None if ur3e_capture is None else ur3e_capture.fovy_deg
    ur10e_camera_fovy_override_deg = (
        None if ur10e_capture is None else ur10e_capture.fovy_deg
    )
    if scene_path == (ROOT / "tasks/turn_light_switch/scene.yaml").resolve():
        model, data = build_turn_light_switch_scene(
            actuation_mode="torque",
            camera_fovy_override_deg=camera_fovy_override_deg,
            ur10e_calibrated_camera_fovy_override_deg=ur10e_camera_fovy_override_deg,
        )
    else:
        model, data = build_workcell(
            actuation_mode="torque",
            camera_fovy_override_deg=camera_fovy_override_deg,
            ur10e_calibrated_camera_fovy_override_deg=ur10e_camera_fovy_override_deg,
        )
    model.options.timestep = float(timestep_s)
    gravity_chains = build_gravity_compensation_chains(model)
    initial_positions = {
        robot_id: read_joint_state(model, data, robot_id)[0] for robot_id in ROBOT_IDS
    }
    position_targets: dict[RobotId, tuple[float, ...]] = {
        robot_id: initial_positions[robot_id] for robot_id in ROBOT_IDS
    }
    velocity_targets: dict[RobotId, tuple[float, ...]] = {
        robot_id: (0.0,) * 6 for robot_id in ROBOT_IDS
    }
    controllers = create_ur_controllers(model, data, gravity_chains)
    stepper = URWorkcellStepper(model, data, controllers)
    final_path = output_path(task)
    actions_by_step: dict[int, list[ActionEvent]] = {}
    for action in actions:
        actions_by_step.setdefault(action.step_index, []).append(action)

    with open_mcap_episode(final_path) as writer:
        action_channels = {
            robot_id: register_json_channel(
                writer,
                f"/robots/{robot_id}/action",
                "ursim.action.v1",
                ACTION_SCHEMA,
            )
            for robot_id in dict.fromkeys(event.robot_id for event in actions)
        }
        state_channels = {
            robot_id: register_json_channel(
                writer,
                f"/robots/{robot_id}/state",
                "ursim.robot_state.v1",
                STATE_SCHEMA,
            )
            for robot_id in selected_robots
        }
        inverse_dynamics_robots = ROBOT_IDS
        record_torque = raw_config.get("record_torque", False)
        torque_channels = (
            {
                robot_id: register_json_channel(
                    writer,
                    f"/robots/{robot_id}/torque",
                    "ursim.joint_torque.v1",
                    TORQUE_SCHEMA,
                )
                for robot_id in inverse_dynamics_robots
            }
            if record_torque
            else {}
        )
        camera_channels: dict[str, tuple[int, int]] = {}
        compressed_image_schema_id = (
            writer.register_schema(
                name="sensor_msgs/msg/CompressedImage",
                encoding="ros2msg",
                data=COMPRESSED_IMAGE_SCHEMA,
            )
            if camera_specs
            else 0
        )
        for spec in camera_specs:
            camera_prefix = f"/cameras/{spec.entity_id}"
            info_channel = register_json_channel(
                writer,
                f"{camera_prefix}/info",
                "ursim.camera_info.v1",
                CAMERA_INFO_SCHEMA,
            )
            frame_info_channel = register_json_channel(
                writer,
                f"{camera_prefix}/rgb_meta",
                "ursim.image_frame.v1",
                IMAGE_SCHEMA,
            )
            image_channel = writer.register_channel(
                topic=f"{camera_prefix}/rgb",
                message_encoding="cdr",
                schema_id=compressed_image_schema_id,
                metadata={"pixel_format": "rgb8", "compression": "png"},
            )
            camera_channels[spec.entity_id] = (frame_info_channel, image_channel)
            writer.add_message(
                info_channel,
                0,
                json_bytes(spec.camera_info),
                0,
                sequence=0,
            )

        counts = {"actions": 0, "robot_state": 0, "images": 0, "torque": 0}
        state_sequences = {robot_id: 0 for robot_id in state_channels}
        camera_sequences = {spec.entity_id: 0 for spec in camera_specs}
        action_sequence = 0
        torque_sequences = {robot_id: 0 for robot_id in torque_channels}
        active_actions: dict[RobotId, ActionEvent] = {}
        keyframe_sequences: dict[RobotId, int] = {}

        def run_episode(render_app: RenderApp | None) -> None:
            nonlocal action_sequence
            acceleration_targets = {robot_id: (0.0,) * 6 for robot_id in ROBOT_IDS}
            for step_index in range(final_step + 1):
                timestamp_ns = time_ns(step_index, timestep_s)
                for event in actions_by_step.get(step_index, ()):
                    acceleration_targets[event.robot_id] = (
                        event.joint_acceleration_rad_s2
                    )
                    active_actions[event.robot_id] = event
                    keyframe_sequences[event.robot_id] = (
                        keyframe_sequences.get(event.robot_id, -1) + 1
                    )
                    position_targets[event.robot_id] = event.joint_target_rad
                    velocity_targets[event.robot_id] = event.joint_velocity_rad_s

                if step_index in action_steps:
                    for robot_id in ROBOT_IDS:
                        active_action = active_actions.get(robot_id)
                        if active_action is None:
                            continue
                        if active_action.gripper_command is not None:
                            set_gripper_position(
                                model, data, active_action.gripper_command
                            )
                        action_command: dict[str, object] = {
                            "type": "joint_position_target",
                            "joint_names": list(STATE_JOINTS),
                            "joint_target_rad": list(active_action.joint_target_rad),
                            "joint_velocity_rad_s": list(
                                active_action.joint_velocity_rad_s
                            ),
                            "joint_acceleration_rad_s2": list(
                                active_action.joint_acceleration_rad_s2
                            ),
                            "keyframe_sequence": keyframe_sequences[robot_id],
                        }
                        if active_action.gripper_command is not None:
                            action_command["gripper_position_command"] = (
                                active_action.gripper_command
                            )
                        action_payload = {
                            "schema_version": "ursim.action.v1",
                            "robot_id": robot_id,
                            "command_sequence": action_sequence,
                            "accepted_at_sim_time_ns": timestamp_ns,
                            "step_index": step_index,
                            "command": action_command,
                        }
                        action_channel = action_channels.get(robot_id)
                        if action_channel is None:
                            raise RuntimeError(
                                f"UR action channel is missing for {robot_id}"
                            )
                        writer.add_message(
                            action_channel,
                            timestamp_ns,
                            json_bytes(action_payload),
                            timestamp_ns,
                            sequence=action_sequence,
                        )
                        counts["actions"] += 1
                        action_sequence += 1

                if step_index in state_steps:
                    for robot_id, channel_id in state_channels.items():
                        sample_sequence = state_sequences[robot_id]
                        state_payload = robot_state_payload(
                            model,
                            data,
                            robot_id,
                            step_index,
                            timestamp_ns,
                            sample_sequence,
                        )
                        writer.add_message(
                            channel_id,
                            timestamp_ns,
                            json_bytes(state_payload),
                            timestamp_ns,
                            sequence=sample_sequence,
                        )
                        state_sequences[robot_id] += 1
                        counts["robot_state"] += 1

                for spec in camera_specs:
                    if step_index not in spec.sample_steps:
                        continue
                    if render_app is None:
                        raise RuntimeError(
                            "Camera sampling was scheduled without a renderer"
                        )
                    frame_sequence = camera_sequences[spec.entity_id]
                    image_bytes = camera_render(
                        model, data, render_app, spec, step_index
                    )
                    frame_info_channel, image_channel = camera_channels[spec.entity_id]
                    frame_payload = {
                        "schema_version": "ursim.image_frame.v1",
                        "entity_id": spec.entity_id,
                        "frame_sequence": frame_sequence,
                        "sim_time_ns": timestamp_ns,
                        "step_index": step_index,
                        "width": spec.width,
                        "height": spec.height,
                        "pixel_format": "rgb8",
                    }
                    writer.add_message(
                        frame_info_channel,
                        timestamp_ns,
                        json_bytes(frame_payload),
                        timestamp_ns,
                        sequence=frame_sequence,
                    )
                    writer.add_message(
                        image_channel,
                        timestamp_ns,
                        encode_compressed_image_cdr(image_bytes, timestamp_ns, "C"),
                        timestamp_ns,
                        sequence=frame_sequence,
                    )
                    camera_sequences[spec.entity_id] += 1
                    counts["images"] += 1
                if step_index < final_step:
                    control_results = stepper.step_ur_workcell(
                        sim_time_s=float(timestamp_ns) / 1_000_000_000.0,
                        ur10e_reference=JointReference(
                            position_rad=position_targets["ur10e"],
                            velocity_rad_s=velocity_targets["ur10e"],
                            acceleration_rad_s2=acceleration_targets["ur10e"],
                        ),
                        ur3e_reference=JointReference(
                            position_rad=position_targets["ur3e"],
                            velocity_rad_s=velocity_targets["ur3e"],
                            acceleration_rad_s2=acceleration_targets["ur3e"],
                        ),
                    )
                    for robot_id in ROBOT_IDS:
                        control_result = control_results[robot_id]
                        feedforward = control_result.feedforward_torque_nm
                        feedback = control_result.feedback_torque_nm
                        requested_torques = control_result.requested_torque_nm
                        applied_torques = control_result.applied_torque_nm
                        torque_channel = torque_channels.get(robot_id)
                        if torque_channel is not None:
                            feedforward_values = feedforward
                            feedback_values = feedback
                            torque_sequence = torque_sequences[robot_id]
                            torque_payload = {
                                "schema_version": "ursim.joint_torque.v1",
                                "robot_id": robot_id,
                                "step_index": step_index,
                                "sim_time_ns": timestamp_ns,
                                "joint_names": list(STATE_JOINTS),
                                "feedforward_torque_nm": list(feedforward_values),
                                "feedback_torque_nm": list(feedback_values),
                                "requested_torque_nm": list(requested_torques),
                                "applied_torque_nm": list(applied_torques),
                                "saturated": [
                                    abs(requested - applied) > 1e-9
                                    for requested, applied in zip(
                                        requested_torques,
                                        applied_torques,
                                        strict=True,
                                    )
                                ],
                            }
                            writer.add_message(
                                torque_channel,
                                timestamp_ns,
                                json_bytes(torque_payload),
                                timestamp_ns,
                                sequence=torque_sequence,
                            )
                            torque_sequences[robot_id] += 1
                            counts["torque"] += 1

        if camera_specs:
            with RenderApp(headless=True) as render_app:
                for spec in camera_specs:
                    camera_matches = [
                        camera
                        for camera in model.cameras.cameras
                        if camera.name.endswith(spec.render_camera_suffix)
                    ]
                    if len(camera_matches) != 1:
                        raise RuntimeError(
                            f"Expected one renderer for {spec.entity_id}; found {len(camera_matches)}"
                        )
                    camera_matches[0].set_render_target(
                        "image", spec.width, spec.height
                    )
                render_app.launch(model)
                render_app.set_all_scene_vis(True)
                render_app.sync(data, wait=True)
                for spec in camera_specs:
                    camera_render(model, data, render_app, spec, step_index=0)
                    print(
                        f"Warmed up camera renderer for {spec.entity_id}; discarded initial frame",
                        flush=True,
                    )
                render_app.sync(data, wait=True)
                run_episode(render_app)
        else:
            run_episode(None)

        writer.add_metadata(
            name="ursim.episode.v1",
            data={
                "task": task,
                "scene": str(scene_path.relative_to(ROOT)),
                "episode_id": final_path.stem,
                "motrixsim_version": "0.10.0",
                "robots": json.dumps(selected_robots, separators=(",", ":")),
                "timestep_s": str(timestep_s),
                "robot_controller": "online_computed_torque",
                "robot_controllers": json.dumps(
                    {robot_id: "online_computed_torque" for robot_id in ROBOT_IDS},
                    separators=(",", ":"),
                ),
                "record_torque": str(record_torque).lower(),
                "robot_controller_gains": json.dumps(
                    {
                        robot_id: {
                            "kp_s_inv_squared": controllers[
                                robot_id
                            ].computed_torque.kp,
                            "kd_s_inv": controllers[robot_id].computed_torque.kd,
                            "effort_limits_nm": controllers[robot_id].torque_limits_nm,
                        }
                        for robot_id in ROBOT_IDS
                    },
                    separators=(",", ":"),
                ),
                "duration_s": str(timestep_s * final_step),
                "robot_state_hz": str(state_hz),
                "action_hz": str(action_hz),
                "camera_config": json.dumps(
                    [
                        spec.camera_info | {"image_hz": spec.image_hz}
                        for spec in camera_specs
                    ],
                    separators=(",", ":"),
                ),
                "sampling_config": json.dumps(
                    {
                        "robot_state_hz": state_hz,
                        "action_hz": action_hz,
                        "camera_image_hz": {
                            spec.entity_id: spec.image_hz for spec in camera_specs
                        },
                        "action_event_count": len(actions),
                    },
                    separators=(",", ":"),
                ),
                "message_counts": json.dumps(counts, separators=(",", ":")),
                "final_step_index": str(final_step),
                "camera_warmup_frames_discarded": str(len(camera_specs)),
            },
        )
        writer.add_metadata(
            name="ursim.recording_config.v1",
            data={
                "snapshot_json": config_snapshot_bytes.decode("utf-8"),
                "snapshot_sha256": hashlib.sha256(config_snapshot_bytes).hexdigest(),
            },
        )
        if record_torque:
            writer.add_metadata(
                name="ursim.torque_recording.v1",
                data={
                    "feedforward_model": RNEA_METHOD,
                    "robots": json.dumps(
                        inverse_dynamics_robots, separators=(",", ":")
                    ),
                },
            )

    return final_path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config", required=True, type=Path, help="task recording YAML"
    )
    args = parser.parse_args()
    output = record_episode(args.config)
    print(f"Saved MCAP episode: {output.relative_to(ROOT)}", flush=True)


if __name__ == "__main__":
    main()
