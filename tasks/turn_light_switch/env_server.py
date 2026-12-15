"""Serve the light-switch MotrixSim episode over RPent's HTTP RPC contract."""

from __future__ import annotations

import argparse
import base64
import ipaddress
import json
import math
import os
import sys
import threading
import time
import xml.etree.ElementTree as ET
from collections.abc import Callable
from datetime import date
from pathlib import Path
from typing import Any, Literal
from uuid import uuid4

import motrixsim as mx
import numpy as np
import yaml
from motrixsim.render import RenderApp

from scripts.contact_wrench import ContactWrenchSensor
from scripts.control_ur10e import (
    GRIPPER_ACTUATOR,
    JOINT_NAMES,
    ROBOT_IDS,
    RobotId,
    build_gravity_compensation_chains,
    read_joint_state,
    set_gripper_position,
)
from scripts.plan_cartesian_trajectory import CartesianMove, plan_move
from scripts.record_dataset import (
    COMPRESSED_IMAGE_SCHEMA,
    encode_compressed_image_cdr,
    encode_rgb_png,
    json_bytes,
    open_mcap_episode,
)
from scripts.transforms import quaternion_xyzw_to_matrix
from scripts.ur_controller import (
    JointReference,
    URWorkcellStepper,
    create_ur_controllers,
)
from scripts.view_ur_workcell_preview import (
    OPTICAL_TO_MOTRIX_CAMERA,
    camera_mount_rotation_looking_at,
    entity_map,
    resolve_controller_base_pose_world,
    rpy_to_quaternion_xyzw,
)
from tasks.turn_light_switch.scene_manifest import (
    contact_point_tcp_m,
    entity_list,
    finite_number,
    load_effective_scene,
    mapping,
)
from tasks.turn_light_switch.view_scene import build_scene

ROOT = Path(__file__).resolve().parents[2]
SCENE_PATH = ROOT / "assets/scenes/ur_workcell/scene.yaml"
TASK_SCENE_PATH = ROOT / "tasks/turn_light_switch/scene.yaml"
ROBOT_ID = "ur10e"
TCP_LINK = "ur10e_flange"
BASE_LINK = "ur10e_base"
SWITCH_LINK = "light_switch_B_socket_switch"
CAMERA_SUFFIX = "ur3e_gemini336_camera_C"
TIMESTEP_S = 0.002
MAX_APPROACH_SPEED_M_S = 0.02
MAX_APPROACH_ACCELERATION_M_S2 = 0.08
MAX_APPROACH_ANGULAR_SPEED_RAD_S = 0.2
MAX_APPROACH_ANGULAR_ACCELERATION_RAD_S2 = 0.4
MAX_TRAJECTORY_DURATION_S = 90.0
APPROACH_OFFSET_M = 0.05
PRESS_OFFSET_M = 0.02
TANGENT_TOLERANCE_M = 0.006
POSE_TOLERANCE_M = 0.002
ORIENTATION_TOLERANCE_RAD = 0.03
SUCCESS_TOLERANCE_RAD = 0.008
SETTLE_TIME_S = 0.5


def _pose_errors(
    target_pose: np.ndarray, measured_pose: np.ndarray
) -> tuple[float, float]:
    """Return Cartesian position and shortest-arc orientation errors."""
    position_error = float(np.linalg.norm(measured_pose[:3] - target_pose[:3]))
    quaternion_dot = min(1.0, abs(float(np.dot(target_pose[3:], measured_pose[3:]))))
    orientation_error = 2.0 * math.acos(quaternion_dot)
    return position_error, orientation_error


OPTICAL_TO_MOTRIX = OPTICAL_TO_MOTRIX_CAMERA.astype(np.float64)
GRIPPER_PREFIX = "ur10e_gemini336_wrist_robotiq_"
GRIPPER_JOINT_NAMES = tuple(
    f"{GRIPPER_PREFIX}{side}_{kind}_joint"
    for side in ("right", "left")
    for kind in ("driver", "coupler", "spring_link", "follower")
)
GRIPPER_ASSET = ROOT / "assets/robots/grippers/robotiq_2f85/2f85.xml"
GRIPPER_CLOSE_SETTLE_S = 5.0
CONTACT_PLANE_GUARD_RADIUS_M = 0.03
BOX_CORNER_SIGNS = np.asarray(
    [
        [-1.0, -1.0, -1.0],
        [-1.0, -1.0, 1.0],
        [-1.0, 1.0, -1.0],
        [-1.0, 1.0, 1.0],
        [1.0, -1.0, -1.0],
        [1.0, -1.0, 1.0],
        [1.0, 1.0, -1.0],
        [1.0, 1.0, 1.0],
    ],
    dtype=np.float64,
)
# Closest corner pairs in the closed pose (right index, left index).
CONTACT_OVERLAP_CORNER_PAIRS = ((1, 5), (5, 1))
ReasonCode = Literal[
    "ik_unreachable", "path_crosses_contact_boundary", "collision_detected"
]

MODEL_RECORDING_EVENT_KINDS = frozenset(
    {
        "model_request_started",
        "model_request_finished",
        "tool_request",
        "tool_result",
        "finish",
        "runtime_stop",
        "env_terminal_state",
    }
)
MODEL_RECORDING_EVENT_SCHEMA = (
    b'{"type":"object","required":["kind","timestamp_ns","data"]}'
)
MODEL_RECORDING_STATE_SCHEMA = b'{"type":"object","required":["schema_version","episode_id","sample_sequence","log_time_ns","source_timestamp_ns","sim_time_ns","tcp_pose"]}'
MODEL_RECORDING_FRAME_SCHEMA = b'{"type":"object","required":["schema_version","episode_id","role","frame_sequence","log_time_ns","source_timestamp_ns","sim_time_ns","width","height","calibration_id"]}'
MODEL_RECORDING_DIAGNOSTIC_SCHEMA = b'{"type":"object","required":["schema_version","episode_id","action_index","target_pose","result"]}'


class _ModelRecording:
    """Serialize one model-run recording without touching Env state."""

    def __init__(self, final_path: Path, hz: float) -> None:
        self.final_path = final_path
        self.recording_id = final_path.stem.removeprefix("model-")
        self.requested_hz = hz
        self.period_ns = max(1, round(1_000_000_000.0 / hz))
        self.started_ns = time.monotonic_ns()
        self.next_due_ns = self.started_ns
        self._lock = threading.RLock()
        self._writer = open_mcap_episode(final_path)
        self._event_channel = self._writer.register_json_channel(
            "/events", "ursim.model_event.v1", MODEL_RECORDING_EVENT_SCHEMA
        )
        self._diagnostic_channel = self._writer.register_json_channel(
            "/evaluation/diagnostics",
            "ursim.evaluation_diagnostic.v1",
            MODEL_RECORDING_DIAGNOSTIC_SCHEMA,
        )
        self._state_channel = self._writer.register_json_channel(
            "/observations/robot_state",
            "ursim.model_robot_state.v1",
            MODEL_RECORDING_STATE_SCHEMA,
        )
        self._frame_channels: dict[str, tuple[int, int]] = {}
        for role in ("overview", "wrist"):
            info_channel = self._writer.register_json_channel(
                f"/observations/frames/{role}/info",
                "ursim.model_frame.v1",
                MODEL_RECORDING_FRAME_SCHEMA,
            )
            image_schema_id = self._writer.register_schema(
                "sensor_msgs/msg/CompressedImage", "ros2msg", COMPRESSED_IMAGE_SCHEMA
            )
            image_channel = self._writer.register_channel(
                f"/observations/frames/{role}/image",
                "cdr",
                image_schema_id,
                metadata={"pixel_format": "rgb8", "compression": "png"},
            )
            self._frame_channels[role] = (info_channel, image_channel)
        self._finished = False
        self._finish_result: dict[str, object] | None = None
        self._authoritative_terminal_state: dict[str, object] | None = None
        self.sample_count = 0
        self.motion_sample_count = 0
        self.idle_sample_count = 0
        self.missing_sample_count = 0
        self.event_count = 0
        self._terminal_event_index: int | None = None
        self.diagnostic_count = 0
        self.capture_failure_count = 0
        self._last_log_time_ns: int | None = None
        self._first_log_time_ns: int | None = None
        self._last_sim_time_ns: int | None = None
        self._state_sequence = 0
        self._frame_sequences = {"overview": 0, "wrist": 0}

    def _write_json(
        self, channel: int, log_time_ns: int, payload: dict[str, object], sequence: int
    ) -> None:
        self._writer.add_message(
            channel,
            log_time_ns,
            json_bytes(payload),
            log_time_ns,
            sequence=sequence,
        )

    def write_event(self, event: dict[str, object]) -> int:
        with self._lock:
            if self._finished:
                raise RuntimeError("recording is already finished")
            if (
                event["kind"] == "env_terminal_state"
                and self._terminal_event_index is not None
            ):
                return self._terminal_event_index
            timestamp_ns = int(event["timestamp_ns"])
            self._write_json(
                self._event_channel,
                timestamp_ns,
                {"schema_version": "ursim.model_event.v1", **event},
                self.event_count,
            )
            self.event_count += 1
            if event["kind"] == "env_terminal_state":
                self._terminal_event_index = self.event_count
            return self.event_count

    def write_diagnostic(
        self,
        *,
        episode_id: str,
        action_index: int,
        target_pose: list[float],
        result: dict[str, object],
    ) -> None:
        with self._lock:
            if self._finished:
                return
            log_time_ns = time.monotonic_ns()
            self._write_json(
                self._diagnostic_channel,
                log_time_ns,
                {
                    "schema_version": "ursim.evaluation_diagnostic.v1",
                    "episode_id": episode_id,
                    "action_index": action_index,
                    "target_pose": target_pose,
                    "result": result,
                    "log_time_ns": log_time_ns,
                },
                self.diagnostic_count,
            )
            self.diagnostic_count += 1

    def write_sample(
        self,
        *,
        episode_id: str,
        observation: dict[str, object],
        task_status: dict[str, object],
        sim_time_s: float,
        log_time_ns: int,
        motion_active: bool,
        missing_samples: int,
    ) -> None:
        with self._lock:
            if self._finished:
                return
            state = observation["state"]
            if not isinstance(state, dict):
                raise TypeError("recording observation state must be an object")
            source_timestamp_ns = int(state["timestamp_ns"])
            sim_time_ns = round(sim_time_s * 1_000_000_000.0)
            state_payload = {
                "schema_version": "ursim.model_robot_state.v1",
                "episode_id": episode_id,
                "sample_sequence": self._state_sequence,
                "log_time_ns": log_time_ns,
                "source_timestamp_ns": source_timestamp_ns,
                "source_time_domain": "wall_clock_ns",
                "sim_time_ns": sim_time_ns,
                "sim_time_s": sim_time_s,
                "task_status": task_status,
                "tcp_pose": state["tcp_pose"],
                "joint_positions": state["joint_positions"],
                "joint_velocities": state["joint_velocities"],
            }
            self._write_json(
                self._state_channel,
                log_time_ns,
                state_payload,
                self._state_sequence,
            )
            self._state_sequence += 1
            frames = observation["frames"]
            if not isinstance(frames, dict):
                raise TypeError("recording observation frames must be an object")
            for role, frame_value in frames.items():
                if role not in self._frame_channels or not isinstance(
                    frame_value, dict
                ):
                    raise ValueError(f"unsupported recording frame role: {role!r}")
                frame_sequence = self._frame_sequences[role]
                frame_timestamp_ns = int(frame_value["timestamp_ns"])
                frame_payload = {
                    "schema_version": "ursim.model_frame.v1",
                    "episode_id": episode_id,
                    "role": role,
                    "frame_sequence": frame_sequence,
                    "log_time_ns": log_time_ns,
                    "source_timestamp_ns": frame_timestamp_ns,
                    "source_time_domain": "wall_clock_ns",
                    "sim_time_ns": sim_time_ns,
                    "width": int(frame_value["width"]),
                    "height": int(frame_value["height"]),
                    "pixel_format": "rgb8",
                    "intrinsics": np.asarray(frame_value["intrinsics"]).tolist(),
                    "T_base_camera": np.asarray(frame_value["T_base_camera"]).tolist(),
                    "calibration_id": frame_value["calibration_id"],
                }
                info_channel, image_channel = self._frame_channels[role]
                self._write_json(
                    info_channel, log_time_ns, frame_payload, frame_sequence
                )
                image_payload = encode_compressed_image_cdr(
                    encode_rgb_png(np.asarray(frame_value["rgb"], dtype=np.uint8)),
                    frame_timestamp_ns,
                    role,
                )
                self._writer.add_message(
                    image_channel,
                    log_time_ns,
                    image_payload,
                    log_time_ns,
                    sequence=frame_sequence,
                )
                self._frame_sequences[role] += 1
            self.sample_count += 1
            self.missing_sample_count += missing_samples
            if motion_active:
                self.motion_sample_count += 1
            else:
                self.idle_sample_count += 1
            self._last_log_time_ns = log_time_ns
            self._first_log_time_ns = (
                log_time_ns
                if self._first_log_time_ns is None
                else self._first_log_time_ns
            )
            self._last_sim_time_ns = sim_time_ns

    def finish(self) -> dict[str, object]:
        with self._lock:
            if self._finish_result is not None:
                return dict(self._finish_result)
            if self._last_log_time_ns is None:
                actual_hz = 0.0
                duration_ns = 0
            else:
                duration_ns = max(
                    0, self._last_log_time_ns - int(self._first_log_time_ns)
                )
                actual_hz = (
                    (self.sample_count - 1) * 1_000_000_000.0 / duration_ns
                    if duration_ns > 0 and self.sample_count > 1
                    else 0.0
                )
            stats: dict[str, object] = {
                "recording_id": self.recording_id,
                "basename": self.final_path.name,
                "requested_hz": self.requested_hz,
                "actual_hz": actual_hz,
                "sample_count": self.sample_count,
                "missing_sample_count": self.missing_sample_count,
                "scheduled_sample_count": self.sample_count + self.missing_sample_count,
                "motion_sample_count": self.motion_sample_count,
                "idle_sample_count": self.idle_sample_count,
                "event_count": self.event_count,
                "diagnostic_count": self.diagnostic_count,
                "capture_failure_count": self.capture_failure_count,
                "duration_ns": duration_ns,
                "time_basis": "monotonic_ns",
                "authoritative_terminal_state": self._authoritative_terminal_state,
            }
            self._writer.add_metadata(
                "ursim.model_recording.v1",
                {
                    key: json.dumps(value) if not isinstance(value, str) else value
                    for key, value in stats.items()
                },
            )
            self._writer.finish()
            self._finished = True
            self._finish_result = stats
            return dict(stats)

    def note_capture_failure(self) -> None:
        with self._lock:
            self.capture_failure_count += 1

    @property
    def terminal_event_recorded(self) -> bool:
        with self._lock:
            return self._terminal_event_index is not None

    def set_authoritative_terminal_state(self, state: dict[str, object]) -> None:
        with self._lock:
            self._authoritative_terminal_state = dict(state)


class _MotionRejection(RuntimeError):
    """A rejected motion with a reason known at the actual throw site."""

    def __init__(self, message: str, reason_code: ReasonCode) -> None:
        super().__init__(message)
        self.reason_code = reason_code


def quaternion_multiply_xyzw(left: np.ndarray, right: np.ndarray) -> np.ndarray:
    lx, ly, lz, lw = (float(component) for component in left)
    rx, ry, rz, rw = (float(component) for component in right)
    return np.asarray(
        [
            lw * rx + lx * rw + ly * rz - lz * ry,
            lw * ry - lx * rz + ly * rw + lz * rx,
            lw * rz + lx * ry - ly * rx + lz * rw,
            lw * rw - lx * rx - ly * ry - lz * rz,
        ],
        dtype=np.float64,
    )


def pose_matrix(pose: np.ndarray) -> np.ndarray:
    result = np.eye(4, dtype=np.float64)
    result[:3, :3] = quaternion_xyzw_to_matrix(pose[3:])
    result[:3, 3] = np.asarray(pose[:3], dtype=np.float64)
    return result


def pose_xyzw(matrix: np.ndarray) -> np.ndarray:
    rotation = matrix[:3, :3]
    trace = float(np.trace(rotation))
    if trace > 0:
        scale = math.sqrt(trace + 1.0) * 2.0
        q = np.asarray(
            [
                (rotation[2, 1] - rotation[1, 2]) / scale,
                (rotation[0, 2] - rotation[2, 0]) / scale,
                (rotation[1, 0] - rotation[0, 1]) / scale,
                0.25 * scale,
            ]
        )
    else:
        index = int(np.argmax(np.diag(rotation)))
        if index == 0:
            scale = (
                math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2
            )
            q = np.asarray(
                [
                    0.25 * scale,
                    (rotation[0, 1] + rotation[1, 0]) / scale,
                    (rotation[0, 2] + rotation[2, 0]) / scale,
                    (rotation[2, 1] - rotation[1, 2]) / scale,
                ]
            )
        elif index == 1:
            scale = (
                math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2
            )
            q = np.asarray(
                [
                    (rotation[0, 1] + rotation[1, 0]) / scale,
                    0.25 * scale,
                    (rotation[1, 2] + rotation[2, 1]) / scale,
                    (rotation[0, 2] - rotation[2, 0]) / scale,
                ]
            )
        else:
            scale = (
                math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2
            )
            q = np.asarray(
                [
                    (rotation[0, 2] + rotation[2, 0]) / scale,
                    (rotation[1, 2] + rotation[2, 1]) / scale,
                    0.25 * scale,
                    (rotation[1, 0] - rotation[0, 1]) / scale,
                ]
            )
    return np.concatenate((matrix[:3, 3], q / np.linalg.norm(q)))


def pose_xyzw_from_translation_rotvec(value: np.ndarray) -> np.ndarray:
    """Convert a metre translation and RTDE rotation vector to xyzw pose."""
    rotation = np.asarray(value[3:], dtype=np.float64)
    angle = float(np.linalg.norm(rotation))
    quaternion = (
        np.asarray([0.0, 0.0, 0.0, 1.0])
        if angle < 1e-12
        else np.concatenate(
            (rotation * (math.sin(angle / 2.0) / angle), [math.cos(angle / 2.0)])
        )
    )
    return np.concatenate((value[:3], quaternion))


def _load_camera_configs() -> dict[str, dict[str, Any]]:
    scene = yaml.safe_load(SCENE_PATH.read_text(encoding="utf-8"))
    entities = entity_map(scene)
    configs: dict[str, dict[str, Any]] = {}
    for role, entity_id in (
        ("overview", "ur3e_gemini336_sim_camera"),
        ("wrist", "ur10e_gemini336_sim_camera"),
    ):
        camera = entities[entity_id]
        width, height = (int(value) for value in camera["resolution_px"])
        projection = camera["native_projection"]
        if (
            projection["model"] != "centered_pinhole_vertical_fov"
            or projection["distortion_applied"]
        ):
            raise ValueError(f"Unsupported simulated camera projection for {entity_id}")
        fovy_rad = math.radians(float(projection["fovy_deg"]))
        focal_length_px = height / (2.0 * math.tan(fovy_rad / 2.0))
        intrinsics = np.asarray(
            [
                [focal_length_px, 0.0, width / 2.0],
                [0.0, focal_length_px, height / 2.0],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        calibration_id = str(camera["calibration_source"])
        calibration_id += "#rendered_centered_pinhole"
        if role == "overview":
            calibration_id += "_aimed_at_switch"
        configs[role] = {
            "entity_id": entity_id,
            "intrinsics": intrinsics,
            "calibration_id": calibration_id,
            "entity": camera,
        }
    return configs


def _closed_gripper_joint_positions() -> dict[str, float]:
    """Simulate the standalone gripper to seed a closed, constraint-consistent pose."""
    world = mx.msd.World()
    world.attach(mx.msd.from_file(str(GRIPPER_ASSET)), other_prefix=GRIPPER_PREFIX)
    model = world.build()
    model.options.timestep = TIMESTEP_S
    data = mx.SceneData(model)
    set_gripper_position(model, data, 255)
    for _ in range(round(GRIPPER_CLOSE_SETTLE_S / TIMESTEP_S)):
        mx.step(model, data)
    return {
        joint_name: float(model.get_joint(joint_name).get_dof_pos(data)[0])
        for joint_name in GRIPPER_JOINT_NAMES
    }


class URSwitchEnv:
    """Own one deterministic MotrixSim task episode and expose bounded RPCs."""

    def __init__(
        self,
        *,
        headless: bool = True,
        start_preset: str = "workcell",
        robot_state_snapshot: Path | None = None,
        disable_switch_collisions: bool = False,
        recording_dir: Path | None = None,
        private_joint_positions: dict[str, tuple[float, ...]] | None = None,
        private_switch_pose_base: tuple[
            tuple[float, float, float], tuple[float, float, float, float]
        ]
        | None = None,
        private_rocker_angle_rad: float | None = None,
        private_cameras: tuple[mx.msd.Camera, ...] = (),
        private_switch_pose_free: bool = False,
        private_camera_mounts: tuple[mx.msd.World, ...] = (),
    ) -> None:
        if start_preset not in {"workcell", "switch_approach"}:
            raise ValueError("start_preset must be workcell or switch_approach")
        self._formal_base_pose_world = pose_matrix(
            resolve_controller_base_pose_world(ROBOT_ID)
        )
        self._headless = headless
        self._start_preset = start_preset
        self._private_switch_pose_base = private_switch_pose_base
        self._private_rocker_angle_rad = private_rocker_angle_rad
        self._private_cameras = private_cameras
        self._private_switch_pose_free = private_switch_pose_free
        self._private_camera_mounts = private_camera_mounts
        self._disable_switch_collisions = disable_switch_collisions
        self._recording_dir = (
            recording_dir.resolve() if recording_dir is not None else None
        )
        if self._recording_dir is not None:
            self._recording_dir.mkdir(parents=True, exist_ok=True)
        self._lock = threading.RLock()
        self._cancel = threading.Event()
        self._action_done = threading.Event()
        self._action_done.set()
        self._active = False
        self._episode_id = ""
        self._phase = "approach"
        self._contact_anchor_base: np.ndarray | None = None
        self._stop_requested = False
        self._seed = 0
        self._first_switch_contact_pair: tuple[str, str] | None = None
        self._switch_contact_seen = False
        self._capture_control_trace = False
        self._last_control_trace: dict[str, dict[str, Any]] = {}
        self._action_index = 0
        self._recording: _ModelRecording | None = None
        self._contact_wrench_sample: dict[str, Any] | None = None
        self._recording_thread: threading.Thread | None = None
        self._recording_stop = threading.Event()
        self._finished_recording: dict[str, object] | None = None
        self._final_task_status: dict[str, Any] | None = None
        self._has_reset = False
        self._initial_joint_positions = self._load_initial_joint_positions(
            robot_state_snapshot
        )
        if private_joint_positions is not None:
            self._initial_joint_positions.update(private_joint_positions)
        self._closed_gripper_positions = _closed_gripper_joint_positions()
        self._camera_configs = _load_camera_configs()
        self._build_episode(seed=0, gripper_command=1.0)

    @staticmethod
    def _load_initial_joint_positions(
        snapshot_path: Path | None,
    ) -> dict[str, tuple[float, ...]]:
        base_scene, _, _ = load_effective_scene()
        positions = {
            str(entity["id"]): tuple(
                finite_number(value, f"{entity['id']}.initial_joint_positions_rad")
                for value in entity["initial_joint_positions_rad"]
            )
            for entity in entity_list(base_scene, "base scene")
            if entity.get("kind") == "robot" and entity.get("id") in ROBOT_IDS
        }
        if snapshot_path is None:
            return positions

        snapshot = json.loads(snapshot_path.read_text(encoding="utf-8"))
        if not isinstance(snapshot, dict):
            raise TypeError("Robot state snapshot must contain a JSON object")
        if (
            type(snapshot.get("schema_version")) is not int
            or snapshot.get("schema_version") != 1
        ):
            raise ValueError("Robot state snapshot schema_version must be 1")
        if snapshot.get("capture_mode") != "read_only_rtde_receive":
            raise ValueError("Robot state snapshot must come from read-only RTDE")
        if snapshot.get("pose_frame") != "tcp":
            raise ValueError("Robot state snapshot pose_frame must be tcp")
        expected_joint_order = [
            "shoulder_pan",
            "shoulder_lift",
            "elbow",
            "wrist_1",
            "wrist_2",
            "wrist_3",
        ]
        if snapshot.get("joint_order") != expected_joint_order:
            raise ValueError("Robot state snapshot joint order is unsupported")
        robots = snapshot.get("robots")
        if not isinstance(robots, dict):
            raise TypeError("Robot state snapshot needs a robots object")
        for robot_id in ROBOT_IDS:
            robot = robots.get(robot_id)
            if not isinstance(robot, dict):
                raise TypeError(f"Robot state snapshot needs a {robot_id} object")
            expected_model = "UR10e" if robot_id == "ur10e" else "UR3e"
            if robot.get("robot_model") != expected_model:
                raise ValueError(
                    f"Robot state snapshot {robot_id} must identify {expected_model}"
                )
            raw_positions = robot.get("joint_positions_rad")
            if not isinstance(raw_positions, list) or len(raw_positions) != len(
                JOINT_NAMES
            ):
                raise ValueError(
                    f"Robot state snapshot {robot_id}.joint_positions_rad must "
                    f"contain {len(JOINT_NAMES)} values"
                )
            positions[robot_id] = tuple(
                finite_number(value, f"{robot_id}.joint_positions_rad[{index}]")
                for index, value in enumerate(raw_positions)
            )
        return positions

    @staticmethod
    def _sample_switch_pose(
        seed: int,
    ) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
        base_scene, task_scene, _ = load_effective_scene()
        switch = entity_list(task_scene, "task scene")[0]
        pose = mapping(switch["preview_pose_in_world"], "light_switch pose")
        position = [
            finite_number(value, "light_switch.preview_pose_in_world.translation_m")
            for value in pose["translation_m"]
        ]
        rpy_values = [
            finite_number(value, "light_switch.preview_pose_in_world.rotation_rpy_rad")
            for value in pose["rotation_rpy_rad"]
        ]
        randomization = mapping(switch["pose_randomization"], "pose_randomization")
        if randomization["enabled"]:
            position_ranges = mapping(
                randomization["position_range_m"],
                "pose_randomization.position_range_m",
            )
            rng = np.random.default_rng(seed)
            for axis_index, axis_name in enumerate(("x", "y", "z")):
                bounds = position_ranges[axis_name]
                if not isinstance(bounds, list) or len(bounds) != 2:
                    raise ValueError(
                        f"position range {axis_name} must contain two values"
                    )
                lower, upper = (
                    finite_number(value, f"position range {axis_name}")
                    for value in bounds
                )
                position[axis_index] = float(rng.uniform(lower, upper))
            yaw_bounds = randomization["yaw_range_rad"]
            if not isinstance(yaw_bounds, list) or len(yaw_bounds) != 2:
                raise ValueError("yaw_range_rad must contain two values")
            rpy_values[2] = float(
                rng.uniform(
                    finite_number(yaw_bounds[0], "yaw_range_rad[0]"),
                    finite_number(yaw_bounds[1], "yaw_range_rad[1]"),
                )
            )
        optical_table = next(
            entity
            for entity in entity_list(base_scene, "base scene")
            if entity.get("id") == "optical_table"
        )
        table_pose = mapping(
            optical_table["pose_in_world"], "optical_table.pose_in_world"
        )
        table_translation = table_pose["translation_m"]
        table_rpy = table_pose["rotation_rpy_rad"]
        position = [
            position[index]
            + finite_number(
                table_translation[index], f"optical_table.translation_m[{index}]"
            )
            for index in range(3)
        ]
        rpy_values = [
            rpy_values[index]
            + finite_number(
                table_rpy[index], f"optical_table.rotation_rpy_rad[{index}]"
            )
            for index in range(3)
        ]
        rotation = rpy_to_quaternion_xyzw(tuple(rpy_values))
        return tuple(position), rotation

    def _set_initial_robot_state(
        self, model: mx.SceneModel, data: mx.SceneData, gripper_command: float
    ) -> None:
        for robot_id, positions in self._initial_joint_positions.items():
            if len(positions) != len(JOINT_NAMES):
                raise ValueError(f"{robot_id} initial joint state must have six values")
            for joint_name, position in zip(JOINT_NAMES, positions, strict=True):
                joint = model.get_joint(f"{robot_id}_{joint_name}")
                if joint is None:
                    raise ValueError(f"Missing joint {robot_id}_{joint_name}")
                lower, upper = np.asarray(joint.range, dtype=np.float64)[0]
                if not lower <= position <= upper:
                    raise ValueError(
                        f"{robot_id}.{joint_name} position {position} is outside "
                        f"[{lower}, {upper}]"
                    )
                joint.set_dof_pos(data, [position])
        data.set_dof_vel(np.zeros_like(np.asarray(data.dof_vel)))
        for joint_name, position in self._closed_gripper_positions.items():
            joint = model.get_joint(joint_name)
            if joint is None:
                raise ValueError(f"Missing gripper joint {joint_name}")
            joint.set_dof_pos(data, [position])
        set_gripper_position(model, data, round(gripper_command * 255.0))
        mx.forward_kinematic(model, data)

    def _build_episode(self, *, seed: int, gripper_command: float) -> None:
        self.model, self.data = build_scene(actuation_mode="torque")
        self._first_switch_contact_pair = None
        self._switch_contact_seen = False
        self._set_initial_robot_state(self.model, self.data, gripper_command)
        initial_camera = next(
            camera
            for camera in self.model.cameras.cameras
            if camera.name.endswith(CAMERA_SUFFIX)
        )
        switch_index = next(
            link.index for link in self.model.links if link.name == SWITCH_LINK
        )
        switch_pose = pose_matrix(self.model.get_link_poses(self.data)[switch_index])
        target_world = (switch_pose @ np.asarray([0.0, -0.00575, 0.020, 1.0]))[:3]
        camera_rotation_override = camera_mount_rotation_looking_at(
            self._camera_configs["overview"]["entity"],
            np.asarray(initial_camera.get_pose(self.data), dtype=np.float32),
            tuple(float(value) for value in target_world),
        )
        switch_pose_in_world = self._sample_switch_pose(seed)
        if self._private_switch_pose_base is not None:
            switch_pose_in_world = (
                tuple(
                    float(value)
                    for value in (
                        self._base_pose_world()
                        @ pose_matrix(
                            np.asarray(
                                [
                                    *self._private_switch_pose_base[0],
                                    *self._private_switch_pose_base[1],
                                ],
                                dtype=np.float64,
                            )
                        )
                    )[:3, 3]
                ),
                tuple(
                    float(value)
                    for value in pose_xyzw(
                        self._base_pose_world()
                        @ pose_matrix(
                            np.asarray(
                                [
                                    *self._private_switch_pose_base[0],
                                    *self._private_switch_pose_base[1],
                                ],
                                dtype=np.float64,
                            )
                        )
                    )[3:]
                ),
            )
        self.model, self.data = build_scene(
            actuation_mode="torque",
            switch_pose_in_world=switch_pose_in_world,
            ur3e_camera_rotation_matrix_override=camera_rotation_override,
            extra_cameras=self._private_cameras,
            switch_pose_free=self._private_switch_pose_free,
            extra_camera_mounts=self._private_camera_mounts,
            disable_switch_collisions=self._disable_switch_collisions,
        )
        if self._disable_switch_collisions:
            switch_collision_geoms = [
                geom
                for geom in self.model.geoms
                if isinstance(geom.name, str)
                and geom.name.startswith("light_switch_C_")
            ]
            if not switch_collision_geoms or any(
                geom.collision_group != 0 or geom.collision_affinity != 0
                for geom in switch_collision_geoms
            ):
                raise RuntimeError("Socket collision geoms were not fully disabled")
        self._set_initial_robot_state(self.model, self.data, gripper_command)
        if self._private_rocker_angle_rad is not None:
            rocker_joint = self.model.get_joint("light_switch_JNT_socket_switch")
            if rocker_joint is None:
                raise RuntimeError("private scene is missing the rocker joint")
            rocker_joint.set_dof_pos(self.data, [self._private_rocker_angle_rad])
            mx.forward_kinematic(self.model, self.data)
        self.model.options.timestep = TIMESTEP_S
        sensor = ContactWrenchSensor(self.model)
        sensor.enable_reports()
        self._contact_wrench_sensor = sensor
        self._contact_wrench_sample = None
        self._gravity_chains = build_gravity_compensation_chains(self.model)
        self._controllers = create_ur_controllers(
            self.model, self.data, self._gravity_chains
        )
        self._workcell_stepper = URWorkcellStepper(
            self.model, self.data, self._controllers
        )
        self._ur3e_hold = read_joint_state(self.model, self.data, "ur3e")[0]
        self._links = {link.name: link.index for link in self.model.links}
        self._joints = {
            name: self.model.get_joint(f"{ROBOT_ID}_{name}") for name in JOINT_NAMES
        }
        self._actuators = {
            name: self.model.get_actuator_index(
                f"{ROBOT_ID}_{name.removesuffix('_joint')}"
            )
            for name in JOINT_NAMES
        }
        if any(
            value is None
            for value in (*self._joints.values(), *self._actuators.values())
        ):
            raise RuntimeError("UR10e scene is missing a joint or position actuator")
        self._cameras = {
            role: next(
                camera
                for camera in self.model.cameras.cameras
                if camera.name.endswith(suffix)
            )
            for role, suffix in (
                ("overview", CAMERA_SUFFIX),
                ("wrist", "ur10e_gemini336_camera_C"),
            )
        }
        self._private_camera_models = {
            camera.name: camera
            for camera in self.model.cameras.cameras
            if isinstance(camera.name, str)
            and camera.name.startswith("private_capture_")
        }
        for role, camera in self._cameras.items():
            width, height = self._camera_configs[role]["entity"]["resolution_px"]
            camera.set_render_target("image", int(width), int(height))
        for camera in self._private_camera_models.values():
            camera.set_render_target("image", 640, 480)
        self._episode_id = uuid4().hex
        self._action_index = 0
        self._sim_time_s = 0.0
        self._phase = "approach"
        self._final_task_status = None
        self._contact_anchor_base = None
        self._stop_requested = False
        self._cancel.clear()
        self._fixed_surface_plane = self._compute_rocker_plane_base()
        self._fixed_tcp_orientation = self._tcp_pose_base()[3:].copy()
        if self._start_preset == "switch_approach":
            quarter_turn = math.radians(-45.0) / 2.0
            approach_rotation = np.asarray(
                [math.sin(quarter_turn), 0.0, 0.0, math.cos(quarter_turn)]
            )
            self._fixed_tcp_orientation = quaternion_multiply_xyzw(
                self._fixed_tcp_orientation, approach_rotation
            )
        _, task_scene, _ = load_effective_scene()
        self._gripper_contact_point_tcp = np.asarray(contact_point_tcp_m(task_scene))
        tcp_rotation_base = quaternion_xyzw_to_matrix(self._fixed_tcp_orientation)
        self._tcp_offset_base = -tcp_rotation_base @ self._gripper_contact_point_tcp
        surface_point, surface_normal = self._fixed_surface_plane
        self._fixed_plane = (
            surface_point + self._tcp_offset_base,
            surface_normal.copy(),
        )
        if self._start_preset == "switch_approach":
            self._set_switch_approach_pose()
        self._render_context = RenderApp(headless=self._headless)
        self.render_app = self._render_context.__enter__()
        self.render_app.launch(self.model)
        self.render_app.set_all_scene_vis(True)
        self.render_app.sync(self.data, wait=True)
        time.sleep(1.0)
        self.render_app.sync(self.data, wait=True)

    def _set_switch_approach_pose(self) -> None:
        target_base = np.r_[
            self._fixed_plane[0] + self._fixed_plane[1] * APPROACH_OFFSET_M,
            self._fixed_tcp_orientation,
        ]
        target_world = pose_xyzw(self._base_pose_world() @ pose_matrix(target_base))
        chain = mx.ik.IkChain(self.model, end_link=TCP_LINK, start_link=BASE_LINK)
        solver = mx.ik.DlsSolver(max_iter=200, tolerance=1e-5, damping=1e-3)
        solution = np.asarray(solver.solve(chain, self.data, target_world)).reshape(-1)
        if solution.size != 8 or float(solution[1]) > 1e-3:
            raise RuntimeError("switch_approach preset has no valid UR10e IK solution")
        targets = solution[2:]
        for joint_name, target in zip(JOINT_NAMES, targets, strict=True):
            joint = self._joints[joint_name]
            lower, upper = np.asarray(joint.range, dtype=np.float64)[0]
            if not lower <= target <= upper:
                raise RuntimeError(
                    f"switch_approach preset exceeds the {joint_name} range"
                )
            joint.set_dof_pos(self.data, [float(target)])
        self.data.set_dof_vel(np.zeros_like(np.asarray(self.data.dof_vel)))
        mx.forward_kinematic(self.model, self.data)
        approach_pose = self._tcp_pose_base()
        contact_point = (
            approach_pose[:3]
            + quaternion_xyzw_to_matrix(approach_pose[3:])
            @ self._gripper_contact_point_tcp
        )
        surface_point, normal = self._fixed_surface_plane
        signed_distance = float(np.dot(contact_point - surface_point, normal))
        self._contact_anchor_base = (
            contact_point - surface_point - signed_distance * normal
        )

    def close(self) -> None:
        with self._lock:
            context = getattr(self, "_render_context", None)
            if context is not None:
                context.__exit__(None, None, None)
                self._render_context = None

    def shutdown(self) -> None:
        """Finish an active recording and release the renderer on server exit."""
        recording_id: str | None = None
        with self._lock:
            if self._recording is not None:
                recording_id = self._recording.recording_id
        if recording_id is not None:
            try:
                self.finish_recording(recording_id)
            except (RuntimeError, ValueError):
                with self._lock:
                    if self._recording is not None:
                        self._recording._writer.abort()
                        self._recording = None
        self.close()

    @property
    def recording_enabled(self) -> bool:
        return self._recording_dir is not None

    @staticmethod
    def _finite_pose(value: object, label: str) -> list[float]:
        if not isinstance(value, list) or len(value) != 7:
            raise ValueError(f"{label} must contain seven finite numbers")
        if any(
            isinstance(item, bool) or not isinstance(item, (int, float))
            for item in value
        ):
            raise ValueError(f"{label} must contain seven finite numbers")
        result = [float(item) for item in value]
        if not np.isfinite(result).all():
            raise ValueError(f"{label} must contain seven finite numbers")
        return result

    @staticmethod
    def _finite_move_args(value: object) -> dict[str, float]:
        fields = ("x", "y", "z", "qx", "qy", "qz", "qw")
        if not isinstance(value, dict) or set(value) != set(fields):
            raise ValueError(
                "move_to args must map x,y,z,qx,qy,qz,qw to seven finite numbers"
            )
        result: dict[str, float] = {}
        for field in fields:
            item = value[field]
            if isinstance(item, bool) or not isinstance(item, (int, float)):
                raise TypeError(
                    "move_to args must map x,y,z,qx,qy,qz,qw to seven finite numbers"
                )
            number = float(item)
            if not math.isfinite(number):
                raise ValueError(
                    "move_to args must map x,y,z,qx,qy,qz,qw to seven finite numbers"
                )
            result[field] = number
        return result

    @staticmethod
    def _validate_record_event(event: object) -> dict[str, object]:
        if not isinstance(event, dict) or set(event) != {
            "kind",
            "timestamp_ns",
            "data",
        }:
            raise ValueError(
                "recording event must contain exactly kind, timestamp_ns, data"
            )
        kind = event["kind"]
        timestamp_ns = event["timestamp_ns"]
        data = event["data"]
        if kind not in MODEL_RECORDING_EVENT_KINDS:
            raise ValueError(f"unsupported recording event kind: {kind!r}")
        if (
            isinstance(timestamp_ns, bool)
            or not isinstance(timestamp_ns, int)
            or timestamp_ns < 0
        ):
            raise ValueError(
                "recording event timestamp_ns must be a nonnegative integer"
            )
        if not isinstance(data, dict):
            raise TypeError("recording event data must be an object")
        data = dict(data)
        allowed: dict[str, set[str]] = {
            "model_request_started": {
                "conversation_id",
                "request_index",
                "model_provider",
                "model_name",
            },
            "model_request_finished": {
                "conversation_id",
                "request_index",
                "model_provider",
                "model_name",
                "status",
                "error_class",
            },
            "tool_request": {"episode_id", "action_index", "tool_name", "args"},
            "tool_result": {
                "episode_id",
                "action_index",
                "tool_name",
                "status",
                "success",
                "motion_started",
                "tcp_pose",
            },
            "finish": {"episode_id", "agent_assessment"},
            "runtime_stop": {"reason"},
            "env_terminal_state": {"episode_id", "environment_success", "phase"},
        }
        if not set(data).issubset(allowed[str(kind)]):
            raise ValueError(
                f"recording event data contains fields not allowed for {kind}"
            )
        if kind in {"model_request_started", "model_request_finished"}:
            for field in ("conversation_id", "model_provider", "model_name"):
                if field in data and not isinstance(data[field], str):
                    raise ValueError(f"recording event {field} must be a string")
            if "request_index" in data and (
                isinstance(data["request_index"], bool)
                or not isinstance(data["request_index"], int)
                or data["request_index"] < 0
            ):
                raise ValueError(
                    "recording request_index must be a nonnegative integer"
                )
            for field in ("status", "error_class"):
                if field in data and not isinstance(data[field], str):
                    raise ValueError(f"recording event {field} must be a string")
        elif kind == "tool_request":
            tool_name = data.get("tool_name")
            if not isinstance(tool_name, str) or not tool_name:
                raise ValueError("tool_request tool_name must be a non-empty string")
            if "episode_id" in data and not isinstance(data["episode_id"], str):
                raise ValueError("tool_request episode_id must be a string")
            if "action_index" in data and (
                isinstance(data["action_index"], bool)
                or not isinstance(data["action_index"], int)
                or data["action_index"] < 0
            ):
                raise ValueError(
                    "tool_request action_index must be a nonnegative integer"
                )
            if "args" in data:
                if tool_name != "move_to":
                    raise ValueError("only move_to tool_request may contain args")
                data["args"] = URSwitchEnv._finite_move_args(data["args"])
        elif kind == "tool_result":
            if not isinstance(data.get("tool_name"), str):
                raise ValueError("tool_result tool_name must be a string")
            if "tcp_pose" in data:
                data["tcp_pose"] = URSwitchEnv._finite_pose(
                    data["tcp_pose"], "tool_result tcp_pose"
                )
            for field in ("status",):
                if field in data and not isinstance(data[field], str):
                    raise ValueError(f"tool_result {field} must be a string")
            for field in ("success", "motion_started"):
                if field in data and not isinstance(data[field], bool):
                    raise ValueError(f"tool_result {field} must be boolean")
        elif kind == "finish":
            if "episode_id" in data and not isinstance(data["episode_id"], str):
                raise ValueError("finish episode_id must be a string")
            if not isinstance(data.get("agent_assessment"), str):
                raise ValueError("finish agent_assessment must be a string")
        elif kind == "runtime_stop":
            if not isinstance(data.get("reason"), str):
                raise ValueError("runtime_stop reason must be a string")
        else:
            if "episode_id" in data and not isinstance(data["episode_id"], str):
                raise ValueError("env_terminal_state episode_id must be a string")
            if (
                "environment_success" not in data
                or data["environment_success"] is not None
                and not isinstance(data["environment_success"], bool)
            ):
                raise ValueError(
                    "env_terminal_state environment_success must be bool or null"
                )
            if not isinstance(data.get("phase"), str):
                raise ValueError("env_terminal_state phase must be a string")
        return {"kind": str(kind), "timestamp_ns": timestamp_ns, "data": dict(data)}

    def start_recording(self, *, hz: float) -> dict[str, object]:
        if self._recording_dir is None:
            raise RuntimeError("model recording is disabled; pass --recording-dir")
        if (
            isinstance(hz, bool)
            or not isinstance(hz, (int, float))
            or not math.isfinite(float(hz))
            or float(hz) <= 0.0
        ):
            raise ValueError("recording hz must be a finite positive number")
        if float(hz) > 1.0 / TIMESTEP_S:
            raise ValueError("recording hz cannot exceed the physics step frequency")
        with self._lock:
            if self._recording is not None:
                raise RuntimeError("a model recording is already active")
            recording_id = uuid4().hex
            final_path = self._recording_dir / f"model-{recording_id}.mcap"
            recording = _ModelRecording(final_path, float(hz))
            self._recording = recording
            self._finished_recording = None
            self._recording_stop.clear()
            self._recording_thread = threading.Thread(
                target=self._recording_sampler, args=(recording,), daemon=True
            )
            self._recording_thread.start()
            return {
                "recording_id": recording.recording_id,
                "basename": final_path.name,
                "requested_hz": float(hz),
            }

    def record_event(
        self, *, recording_id: str, event: dict[str, object]
    ) -> dict[str, object]:
        validated = self._validate_record_event(event)
        with self._lock:
            recording = self._recording
            if recording is None or recording.recording_id != recording_id:
                if (
                    self._finished_recording is not None
                    and self._finished_recording.get("recording_id") == recording_id
                ):
                    return {
                        "accepted": True,
                        "recording_id": recording_id,
                        "event_index": self._finished_recording.get("event_count", 0),
                    }
                raise ValueError("unknown recording_id")
        event_index = recording.write_event(validated)
        return {
            "accepted": True,
            "recording_id": recording_id,
            "event_index": event_index,
        }

    def _authoritative_terminal_state(self) -> dict[str, object]:
        if not self._has_reset:
            return {
                "environment_success": None,
                "phase": "uninitialized",
                "switch_angle_rad": None,
            }
        task_status = self._task_status()
        return {
            "episode_id": self._episode_id,
            "environment_success": task_status["environment_success"],
            "phase": task_status["phase"],
            "switch_angle_rad": self._switch_angle_rad(),
        }

    def _switch_angle_rad(self) -> float:
        return float(
            self.model.get_joint("light_switch_JNT_socket_switch").get_dof_pos(
                self.data
            )[0]
        )

    def finish_recording(self, recording_id: str) -> dict[str, object]:
        with self._lock:
            recording = self._recording
            if recording is None:
                if (
                    self._finished_recording is not None
                    and self._finished_recording.get("recording_id") == recording_id
                ):
                    return dict(self._finished_recording)
                raise ValueError("unknown recording_id")
            if recording.recording_id != recording_id:
                raise ValueError("unknown recording_id")
            self._recording_stop.set()
            sampler = self._recording_thread
        if sampler is not None:
            sampler.join(timeout=5.0)
        with self._lock:
            if self._recording is not recording:
                return dict(self._finished_recording or {})
            authoritative_terminal_state = self._authoritative_terminal_state()
            recording.set_authoritative_terminal_state(authoritative_terminal_state)
            if not self._active:
                self._sample_recording_locked(recording, force=True)
            if not recording.terminal_event_recorded:
                recording.write_event(
                    {
                        "kind": "env_terminal_state",
                        "timestamp_ns": time.monotonic_ns(),
                        "data": {
                            key: value
                            for key, value in authoritative_terminal_state.items()
                            if key != "switch_angle_rad"
                        },
                    }
                )
            result = recording.finish()
            self._finished_recording = result
            self._recording = None
            self._recording_thread = None
            return dict(result)

    def _recording_sampler(self, recording: _ModelRecording) -> None:
        sleep_s = min(0.05, recording.period_ns / 1_000_000_000.0 / 2.0)
        while not self._recording_stop.wait(sleep_s):
            if not self._has_reset or self._active:
                continue
            with self._lock:
                if self._recording is not recording or self._active:
                    continue
                try:
                    self._sample_recording_locked(recording, force=False)
                except (RuntimeError, ValueError, TypeError):
                    recording.note_capture_failure()

    def _sample_recording_locked(
        self, recording: _ModelRecording, *, force: bool
    ) -> None:
        now_ns = time.monotonic_ns()
        if force:
            missing_samples = 0
            recording.next_due_ns = now_ns + recording.period_ns
        else:
            if now_ns < recording.next_due_ns:
                return
            missed_slots = (now_ns - recording.next_due_ns) // recording.period_ns
            missing_samples = int(missed_slots)
            recording.next_due_ns += (missed_slots + 1) * recording.period_ns
        observation, info = self._observation_pair()
        recording.write_sample(
            episode_id=self._episode_id,
            observation=observation,
            task_status=info["task_status"],
            sim_time_s=self._sim_time_s,
            log_time_ns=now_ns,
            motion_active=self._active,
            missing_samples=missing_samples,
        )

    def get_env_meta(self) -> dict[str, Any]:
        return {
            "task": "turn_on_light_switch",
            "backend": "sim",
            "robot_id": ROBOT_ID,
            "frame": "ur_base",
            "units": "metres_xyzw",
            "capabilities": {
                "move_to": True,
                "read_contact_wrench": True,
                "finalize_episode": True,
            },
            "orientation_mode": "xyzw",
            "limits": {"max_duration_s": MAX_TRAJECTORY_DURATION_S},
            "camera_names": ["overview", "wrist"],
            "simulator": "MotrixSim",
            "simulator_version": "0.10.0",
            "camera_pose_mode": "fixed_workcell_mount_aimed_at_default_switch",
            "reset_seed_behavior": "switch_pose_only",
            "start_preset": self._start_preset,
            "switch_collisions_disabled": self._disable_switch_collisions,
            "gripper_command": 1.0,
        }

    def reset(
        self, *, seed: int, gripper_command: float = 1.0
    ) -> tuple[dict[str, Any], dict[str, Any]]:
        if isinstance(seed, bool) or not isinstance(seed, int) or seed < 0:
            raise ValueError("seed must be a nonnegative integer")
        if (
            isinstance(gripper_command, bool)
            or not isinstance(gripper_command, (int, float))
            or not math.isfinite(gripper_command)
            or float(gripper_command) != 1.0
        ):
            raise ValueError("light-switch task requires gripper_command=1.0 (closed)")
        with self._lock:
            if not self._action_done.is_set():
                raise RuntimeError("cannot reset while a trajectory is active")
            self.close()
            self._seed = seed
            self._build_episode(seed=seed, gripper_command=float(gripper_command))
            self._has_reset = True
            observation, info = self._observation_pair()
            recording = self._recording
            if recording is not None:
                try:
                    self._sample_recording_locked(recording, force=True)
                except (RuntimeError, ValueError, TypeError):
                    recording.note_capture_failure()
            return observation, info

    def observe(self) -> tuple[dict[str, Any], dict[str, Any]]:
        with self._lock:
            return self._observation_pair()

    def read_contact_wrench(
        self, *, expected_episode_id: str, include_diagnostics: bool = False
    ) -> dict[str, Any]:
        """Return the most recent completed-step tool contact wrench."""
        with self._lock:
            self._validate_episode(expected_episode_id)
            if self._contact_wrench_sample is None:
                return {"status": "unavailable"}
            sample = dict(self._contact_wrench_sample)
            if not include_diagnostics:
                sample.pop("torque_may_have_residual", None)
            return sample

    def request_stop(
        self, *, expected_episode_id: str | None = None, timeout_s: float = 5.0
    ) -> dict[str, Any]:
        episode_id = self._episode_id
        if expected_episode_id is not None and expected_episode_id != episode_id:
            raise ValueError("episode id does not match the current simulation episode")
        self._stop_requested = True
        self._cancel.set()
        if not self._action_done.wait(timeout=timeout_s):
            return {
                "success": False,
                "stopped": False,
                "episode_id": episode_id,
                "error": "stop timed out",
            }
        with self._lock:
            if episode_id != self._episode_id:
                return {
                    "success": False,
                    "stopped": False,
                    "episode_id": self._episode_id,
                    "error": "episode changed while stop was pending",
                }
            if not self._active:
                self._phase = "stopped"
        return {
            "success": True,
            "stopped": True,
            "active_action": False,
            "episode_id": episode_id,
        }

    def move_to(
        self,
        *,
        target_pose: list[float],
        expected_episode_id: str,
    ) -> dict[str, Any]:
        return self._public_move_result(
            self._move_to(
                target_pose=target_pose,
                expected_episode_id=expected_episode_id,
                on_waypoint=None,
                on_step=None,
            )
        )

    def finalize_episode(self, *, expected_episode_id: str) -> dict[str, Any]:
        """Settle the switch state while holding both robots under closed-loop control."""
        with self._lock:
            self._validate_episode(expected_episode_id)
            if self._final_task_status is not None:
                return dict(self._final_task_status)
            if self._stop_requested or self._cancel.is_set():
                raise RuntimeError("episode is stopped")
            if not self._action_done.is_set():
                raise RuntimeError("cannot finalize while a trajectory is active")
            self._action_done.clear()
            self._active = True
            try:
                released, reached_target = self._settle_switch_state(
                    closed_episode=True
                )
                if self._cancel.is_set():
                    raise RuntimeError("episode finalization was cancelled")
                self._final_task_status = {
                    "episode_id": self._episode_id,
                    "phase": self._phase,
                    "environment_success": bool(released and reached_target),
                    "operator_verdict": None,
                }
                return dict(self._final_task_status)
            finally:
                self._active = False
                self._action_done.set()

    def _settle_switch_state(self, *, closed_episode: bool) -> tuple[bool, bool]:
        """Advance the switch settling window while recomputing joint torques."""
        ur10e_hold = read_joint_state(self.model, self.data, "ur10e")[0]
        for _ in range(math.ceil(SETTLE_TIME_S / TIMESTEP_S)):
            if self._cancel.is_set():
                return False, False
            self._step_controlled(list(ur10e_hold))
            self._sim_time_s += TIMESTEP_S
            self._sample_contact_wrench()
            recording = self._recording
            if recording is not None:
                try:
                    self._sample_recording_locked(recording, force=False)
                except (RuntimeError, ValueError, TypeError):
                    recording.note_capture_failure()
        released = self._switch_released()
        reached_target = (
            abs(self._switch_angle_rad() - self._target_switch_angle())
            <= SUCCESS_TOLERANCE_RAD
        )
        if closed_episode or released and (self._switch_contact_seen or reached_target):
            self._phase = "complete"
        return released, reached_target

    def _public_move_result(self, result: dict[str, Any]) -> dict[str, Any]:
        public = {
            key: result[key]
            for key in (
                "success",
                "status",
                "motion_started",
                "orientation_error_rad",
            )
            if key in result
        }
        if "tcp_pose" in result:
            public["tcp_pose"] = result["tcp_pose"]
        elif result.get("motion_started") and result.get("status") == "interrupted":
            with self._lock:
                public["tcp_pose"] = self._tcp_pose_base().tolist()
        if "position_error_m" in result:
            public["position_error_m"] = result["position_error_m"]
        return public

    def _move_to_with_recording(
        self,
        *,
        target_pose: list[float],
        expected_episode_id: str,
        on_waypoint: Callable[[int, list[float], list[float]], None],
        on_step: Callable[[int], None],
    ) -> dict[str, Any]:
        """Execute the normal Env move with synchronous recording callbacks."""
        return self._move_to(
            target_pose=target_pose,
            expected_episode_id=expected_episode_id,
            on_waypoint=on_waypoint,
            on_step=on_step,
        )

    def _move_to(
        self,
        *,
        target_pose: list[float],
        expected_episode_id: str,
        on_waypoint: Callable[[int, list[float], list[float]], None] | None,
        on_step: Callable[[int], None] | None,
    ) -> dict[str, Any]:
        with self._lock:
            action_index = self._action_index
            self._action_index += 1
            result = self._move_to_impl(
                target_pose=target_pose,
                expected_episode_id=expected_episode_id,
                on_waypoint=on_waypoint,
                on_step=on_step,
            )
            if expected_episode_id != self._episode_id:
                return result
            result["switch_diagnostic"] = {
                "switch_angle_rad": self._switch_angle_rad(),
                "released": self._switch_released(),
                "contact_seen": self._switch_contact_seen,
                "first_contact_pair": self._first_switch_contact_pair,
            }
            recording = self._recording
            if recording is not None:
                try:
                    diagnostic_target = (
                        [float(value) for value in target_pose]
                        if isinstance(target_pose, list)
                        and len(target_pose) == 7
                        and all(
                            isinstance(value, (int, float))
                            and not isinstance(value, bool)
                            and math.isfinite(float(value))
                            for value in target_pose
                        )
                        else []
                    )
                    recording.write_diagnostic(
                        episode_id=self._episode_id,
                        action_index=action_index,
                        target_pose=diagnostic_target,
                        result=result,
                    )
                except (TypeError, ValueError):
                    recording.note_capture_failure()
        return result

    def _move_to_impl(
        self,
        *,
        target_pose: list[float],
        expected_episode_id: str,
        on_waypoint: Callable[[int, list[float], list[float]], None] | None,
        on_step: Callable[[int], None] | None,
    ) -> dict[str, Any]:
        target = np.asarray(target_pose, dtype=np.float64)
        if target.shape != (7,) or not np.isfinite(target).all():
            return self._rejected("target_pose must be a finite seven-element pose")
        if self._stop_requested:
            return self._rejected("episode is stopped")

        with self._lock:
            try:
                self._validate_episode(expected_episode_id)
                if self._stop_requested or self._cancel.is_set():
                    return self._rejected("episode is stopped")
                if self._final_task_status is not None:
                    return self._rejected("episode is already finalized")
                quaternion_norm = float(np.linalg.norm(target[3:]))
                if abs(quaternion_norm - 1.0) > 1e-3:
                    raise ValueError("target quaternion must be normalized")
                target[3:] /= quaternion_norm
                phase = "approach"
                return self._execute_target(
                    target,
                    phase,
                    on_waypoint=on_waypoint,
                    on_step=on_step,
                )
            except _MotionRejection as error:
                return self._rejected(str(error), error.reason_code)
            except (ValueError, RuntimeError) as error:
                return self._rejected(str(error))

    def _return_to_start_for_baseline(
        self, *, target_pose: list[float], expected_episode_id: str
    ) -> dict[str, Any]:
        """Run the final baseline return after task completion using sim checks."""
        target = np.asarray(target_pose, dtype=np.float64)
        if target.shape != (7,) or not np.isfinite(target).all():
            return self._rejected("target_pose must be a finite seven-element pose")
        with self._lock:
            try:
                self._validate_episode(expected_episode_id)
                if self._phase != "complete":
                    raise ValueError("baseline return requires a completed task phase")
                quaternion_norm = float(np.linalg.norm(target[3:]))
                if abs(quaternion_norm - 1.0) > 1e-3:
                    raise ValueError("target quaternion must be normalized")
                target[3:] /= quaternion_norm
                result = self._execute_target(target, "return")
                if result.get("status") == "reached":
                    self._settle_switch_state(closed_episode=False)
                    result["tcp_pose"] = self._tcp_pose_base().tolist()
                    result["task_status"] = self._task_status()
                return result
            except _MotionRejection as error:
                return self._rejected(str(error), error.reason_code)
            except (ValueError, RuntimeError) as error:
                return self._rejected(str(error))

    def _validate_episode(self, expected_episode_id: str) -> None:
        if expected_episode_id != self._episode_id:
            raise ValueError("episode id does not match the current simulation episode")

    @staticmethod
    def _rejected(
        message: str, reason_code: ReasonCode | None = None
    ) -> dict[str, Any]:
        result: dict[str, Any] = {
            "success": False,
            "motion_started": False,
            "status": "rejected",
            "error": message,
        }
        if reason_code is not None:
            result["reason_code"] = reason_code
        return result

    def _execute_target(
        self,
        target_base: np.ndarray,
        phase: str,
        *,
        on_waypoint: Callable[[int, list[float], list[float]], None] | None = None,
        on_step: Callable[[int], None] | None = None,
    ) -> dict[str, Any]:
        if not self._action_done.is_set():
            return self._rejected("another trajectory is active")
        self._action_done.clear()
        self._active = True
        motion_started = False
        try:
            if self._stop_requested or self._cancel.is_set():
                return self._rejected("episode is stopped")
            base_pose_world = self._base_pose_world()
            current_base = self._tcp_pose_base()
            delta_base = target_base[:3] - current_base[:3]
            plan_data = self._clone_data()
            try:
                trajectory = plan_move(
                    self.model,
                    plan_data,
                    CartesianMove(
                        tuple(float(value) for value in delta_base),
                        acceleration_m_s2=MAX_APPROACH_ACCELERATION_M_S2,
                        speed_m_s=MAX_APPROACH_SPEED_M_S,
                        target_orientation_xyzw=tuple(
                            float(value) for value in target_base[3:]
                        ),
                        angular_acceleration_rad_s2=MAX_APPROACH_ANGULAR_ACCELERATION_RAD_S2,
                        angular_speed_rad_s=MAX_APPROACH_ANGULAR_SPEED_RAD_S,
                        max_duration_s=MAX_TRAJECTORY_DURATION_S,
                        sample_hz=25.0,
                    ),
                    base_pose_world=tuple(
                        float(value) for value in pose_xyzw(base_pose_world)
                    ),
                    tcp_link=TCP_LINK,
                )
            except RuntimeError as error:
                raise _MotionRejection(str(error), "ik_unreachable") from error
            self._validate_trajectory(trajectory)
            if self._stop_requested or self._cancel.is_set():
                return self._rejected("trajectory cancelled before execution")
            trajectory_start_time_s = self._sim_time_s
            if float(trajectory["duration_s"]) == 0.0:
                if self._stop_requested or self._cancel.is_set():
                    return self._rejected("trajectory cancelled before completion")
                settle_interrupted = self._commit_reached_phase(phase)
                if settle_interrupted:
                    return {
                        "success": False,
                        "motion_started": False,
                        "status": "interrupted",
                        "error": "task evaluation stopped by request",
                    }
                return {
                    "success": True,
                    "motion_started": False,
                    "status": "reached",
                    "tcp_pose": self._tcp_pose_base().tolist(),
                    "task_status": self._task_status(),
                }

            motion_started = True
            previous_time_s = 0.0
            for sample in trajectory["waypoints"]:
                if self._cancel.is_set():
                    self._phase = "stopped"
                    return {
                        "success": False,
                        "motion_started": True,
                        "status": "interrupted",
                        "error": "trajectory stopped by request",
                    }
                joint_targets = sample["joint_target_rad"]
                sample_time_s = float(sample["accept_at_sim_time_s"])
                if on_waypoint is not None:
                    on_waypoint(
                        round((trajectory_start_time_s + sample_time_s) / TIMESTEP_S),
                        joint_targets,
                        sample["joint_velocity_rad_s"],
                    )
                step_count = max(
                    1, math.ceil((sample_time_s - previous_time_s) / TIMESTEP_S)
                )
                previous_time_s = sample_time_s
                for _ in range(step_count):
                    if self._cancel.is_set():
                        self._phase = "stopped"
                        return {
                            "success": False,
                            "motion_started": True,
                            "status": "interrupted",
                            "error": "trajectory stopped by request",
                        }
                    self._step_controlled(joint_targets, sample["joint_velocity_rad_s"])
                    self._sim_time_s += TIMESTEP_S
                    self._sample_contact_wrench()
                    if on_step is not None:
                        on_step(round(self._sim_time_s / TIMESTEP_S))
                    recording = self._recording
                    if recording is not None:
                        try:
                            self._sample_recording_locked(recording, force=False)
                        except (RuntimeError, ValueError, TypeError):
                            recording.note_capture_failure()
                    self._check_contacts(phase)
            settle_steps = math.ceil(10.0 / TIMESTEP_S)
            for _ in range(settle_steps):
                if self._cancel.is_set():
                    self._phase = "stopped"
                    return {
                        "success": False,
                        "motion_started": True,
                        "status": "interrupted",
                        "error": "trajectory stopped while settling",
                    }
                self._step_controlled(joint_targets)
                self._sim_time_s += TIMESTEP_S
                self._sample_contact_wrench()
                if on_step is not None:
                    on_step(round(self._sim_time_s / TIMESTEP_S))
                recording = self._recording
                if recording is not None:
                    try:
                        self._sample_recording_locked(recording, force=False)
                    except (RuntimeError, ValueError, TypeError):
                        recording.note_capture_failure()
                measured_pose = self._tcp_pose_base()
                position_error, orientation_error = _pose_errors(
                    target_base, measured_pose
                )
                if (
                    position_error <= POSE_TOLERANCE_M
                    and orientation_error <= ORIENTATION_TOLERANCE_RAD
                ):
                    break
                self._check_contacts(phase)
            final_pose = self._tcp_pose_base()
            if not np.isfinite(final_pose).all():
                raise RuntimeError("simulated TCP pose is not finite")
            position_error, orientation_error = _pose_errors(target_base, final_pose)
            if (
                position_error > POSE_TOLERANCE_M
                or orientation_error > ORIENTATION_TOLERANCE_RAD
            ):
                return {
                    "success": False,
                    "motion_started": True,
                    "status": "not_reached",
                    "tcp_pose": final_pose.tolist(),
                    "position_error_m": position_error,
                    "orientation_error_rad": orientation_error,
                }
            settle_interrupted = self._commit_reached_phase(phase)
            if settle_interrupted:
                return {
                    "success": False,
                    "motion_started": True,
                    "status": "interrupted",
                    "error": "task evaluation stopped by request",
                }
            return {
                "success": True,
                "motion_started": True,
                "status": "reached",
                "tcp_pose": self._tcp_pose_base().tolist(),
                "task_status": self._task_status(),
            }
        except _MotionRejection as error:
            if motion_started and phase != "return":
                self._phase = "stopped"
            return {
                "success": False,
                "motion_started": motion_started,
                "status": "interrupted" if motion_started else "rejected",
                "error": str(error),
                "reason_code": error.reason_code,
            }
        except (RuntimeError, ValueError) as error:
            if motion_started and phase != "return":
                self._phase = "stopped"
            return {
                "success": False,
                "motion_started": motion_started,
                "status": "interrupted" if motion_started else "rejected",
                "error": str(error),
            }
        finally:
            self._active = False
            self._action_done.set()

    def _commit_reached_phase(self, phase: str) -> bool:
        if phase != "return":
            self._phase = "approach"
        return self._cancel.is_set()

    def _clone_data(self) -> mx.SceneData:
        clone = mx.SceneData(self.model)
        clone.set_dof_pos(np.asarray(self.data.dof_pos).copy(), self.model)
        clone.set_dof_vel(np.asarray(self.data.dof_vel).copy())
        clone.actuator_ctrls = np.asarray(self.data.actuator_ctrls).copy()
        mx.forward_kinematic(self.model, clone)
        return clone

    def _validate_trajectory(self, trajectory: dict[str, Any]) -> None:
        for sample in trajectory["waypoints"]:
            targets = np.asarray(sample["joint_target_rad"], dtype=np.float64)
            if targets.shape != (6,) or not np.isfinite(targets).all():
                raise RuntimeError("IK returned invalid UR10e joint targets")
            for joint_name, target in zip(JOINT_NAMES, targets, strict=True):
                joint = self._joints[joint_name]
                lower, upper = np.asarray(joint.range, dtype=np.float64)[0]
                if target < lower or target > upper:
                    raise RuntimeError(
                        f"IK target for {joint_name} exceeds its joint range"
                    )
            pose_base = np.asarray(sample.get("pose_xyzw"), dtype=np.float64)
            if pose_base.shape != (7,) or not np.isfinite(pose_base).all():
                raise RuntimeError(
                    "Cartesian planner returned an invalid pose waypoint"
                )
            # Switch-plane, press-depth, anchor, and collision checks use
            # privileged scene state and are not motion-admission criteria.

    def _check_contacts(self, phase: str) -> None:
        del phase
        if self._first_switch_contact_pair is None:
            query = self.model.get_contact_query(self.data)
            for geom_index, name in enumerate(self.model.geom_names):
                if not isinstance(name, str) or not name.startswith("ur10e_"):
                    continue
                for other_index in query.contacting_geoms(geom_index):
                    other = self.model.geom_names[int(other_index)]
                    if isinstance(other, str) and other.startswith("light_switch_"):
                        self._first_switch_contact_pair = (name, other)
                        break
                if self._first_switch_contact_pair is not None:
                    break
        # Keep first switch-contact evidence for diagnostics without stopping
        # motion based on simulator-only contact state.

    def _step_controlled(
        self,
        desired_ur10e: list[float],
        desired_velocity_ur10e: list[float] | None = None,
    ) -> None:
        control_trace: dict[str, dict[str, Any]] = {}
        before_states: dict[RobotId, tuple[tuple[float, ...], tuple[float, ...]]] = {}
        if self._capture_control_trace:
            for robot_id in ROBOT_IDS:
                before_states[robot_id] = read_joint_state(
                    self.model, self.data, robot_id
                )
        control_results = self._workcell_stepper.step_ur_workcell(
            sim_time_s=self._sim_time_s,
            ur10e_reference=JointReference(
                position_rad=tuple(desired_ur10e),
                velocity_rad_s=tuple(
                    (0.0,) * 6
                    if desired_velocity_ur10e is None
                    else desired_velocity_ur10e
                ),
            ),
            ur3e_reference=JointReference(
                position_rad=tuple(self._ur3e_hold),
                velocity_rad_s=(0.0,) * 6,
            ),
        )
        if not self._capture_control_trace:
            return
        for robot_id in ROBOT_IDS:
            target = desired_ur10e if robot_id == "ur10e" else self._ur3e_hold
            desired_velocity = desired_velocity_ur10e if robot_id == "ur10e" else None
            velocity_target = (
                (0.0,) * 6 if desired_velocity is None else desired_velocity
            )
            control_result = control_results[robot_id]
            feedforward = control_result.feedforward_torque_nm
            feedback = control_result.feedback_torque_nm
            requested = control_result.requested_torque_nm
            accepted = control_result.applied_torque_nm
            if self._capture_control_trace:
                position_before, velocity_before = before_states[robot_id]
                control_trace[robot_id] = {
                    "joint_position_target_rad": list(target),
                    "joint_velocity_target_rad_s": list(velocity_target),
                    "joint_position_before_step_rad": list(position_before),
                    "joint_velocity_before_step_rad_s": list(velocity_before),
                    "feedforward_torque_nm": list(feedforward),
                    "feedback_torque_nm": list(feedback),
                    "requested_torque_nm": list(requested),
                    "accepted_torque_nm": list(accepted),
                    "torque_limit_nm": list(
                        self._controllers[robot_id].torque_limits_nm
                    ),
                    "saturated": [
                        abs(request - output) > 1e-9
                        for request, output in zip(requested, accepted, strict=True)
                    ],
                }
        if self._capture_control_trace:
            for robot_id, trace in control_trace.items():
                position_after, velocity_after = read_joint_state(
                    self.model, self.data, robot_id
                )
                trace["joint_position_after_step_rad"] = list(position_after)
                trace["joint_velocity_after_step_rad_s"] = list(velocity_after)
            self._last_control_trace = control_trace

    def _base_pose_world(self) -> np.ndarray:
        return self._formal_base_pose_world.copy()

    def _sample_contact_wrench(self) -> None:
        sensor = self._contact_wrench_sensor
        try:
            tcp_pose = self._tcp_pose_world()
            reading = sensor.sample(
                self.data,
                finished_step_time_s=self._sim_time_s,
                active_tcp_rotation_world=quaternion_xyzw_to_matrix(tcp_pose[3:]),
            )
            self._contact_wrench_sample = {
                "status": "ok",
                "sim_time_s": reading.sim_time_s,
                "frame": "tcp",
                "force_n": list(reading.force_tcp_n),
                "torque_nm": list(reading.torque_flange_tcp_nm),
            }
            if reading.torque_may_have_residual:
                self._contact_wrench_sample["torque_may_have_residual"] = True
        except (ValueError, RuntimeError, TypeError, IndexError):
            self._contact_wrench_sample = {"status": "invalid"}

    def _tcp_pose_world(self) -> np.ndarray:
        poses = self.model.get_link_poses(self.data)
        return np.asarray(poses[self._links[TCP_LINK]], dtype=np.float64)

    def _tcp_pose_base(self) -> np.ndarray:
        return pose_xyzw(
            np.linalg.inv(self._base_pose_world()) @ pose_matrix(self._tcp_pose_world())
        )

    def _rocker_plane_world(self) -> tuple[np.ndarray, np.ndarray]:
        poses = self.model.get_link_poses(self.data)
        switch_pose = pose_matrix(poses[self._links[SWITCH_LINK]])
        point_local = np.asarray([0.0, -0.00575, 0.020, 1.0])
        point_world = (switch_pose @ point_local)[:3]
        normal_world = switch_pose[:3, :3] @ np.asarray([0.0, -1.0, 0.0])
        return point_world, normal_world / np.linalg.norm(normal_world)

    def _plane_world(self) -> tuple[np.ndarray, np.ndarray]:
        point_world, normal_world = self._rocker_plane_world()
        tcp_rotation_world = pose_matrix(self._tcp_pose_world())[:3, :3]
        tcp_point_world = (
            point_world - tcp_rotation_world @ self._gripper_contact_point_tcp
        )
        return tcp_point_world, normal_world

    def _compute_rocker_plane_base(self) -> tuple[np.ndarray, np.ndarray]:
        point_world, normal_world = self._rocker_plane_world()
        world_base_inverse = np.linalg.inv(self._base_pose_world())
        point_base = (world_base_inverse @ np.r_[point_world, 1.0])[:3]
        normal_base = world_base_inverse[:3, :3] @ normal_world
        return point_base, normal_base / np.linalg.norm(normal_base)

    def _plane_base(self) -> tuple[np.ndarray, np.ndarray]:
        point, normal = self._fixed_plane
        return point.copy(), normal.copy()

    def _motion_geometry(self) -> dict[str, Any]:
        surface_point, normal = self._fixed_surface_plane
        return {
            "plane_point_base_m": surface_point.tolist(),
            "plane_normal_base": normal.tolist(),
            "tcp_offset_base_m": self._tcp_offset_base.tolist(),
            "approach_offset_m": APPROACH_OFFSET_M,
            "press_offset_m": PRESS_OFFSET_M,
        }

    def _task_status(self) -> dict[str, Any]:
        if self._final_task_status is not None:
            return dict(self._final_task_status)
        target_angle = self._target_switch_angle()
        current_angle = self._switch_angle_rad()
        environment_success = None
        if self._phase == "complete":
            environment_success = (
                abs(current_angle - target_angle) <= SUCCESS_TOLERANCE_RAD
                and self._switch_released()
            )
        return {
            "episode_id": self._episode_id,
            "phase": self._phase,
            "environment_success": environment_success,
            "operator_verdict": None,
        }

    def _target_switch_angle(self) -> float:
        _, config, _ = load_effective_scene()
        switch = config["entities"][0]
        return float(switch["target_joint_position_rad"])

    def _switch_released(self) -> bool:
        query = self.model.get_contact_query(self.data)
        for geom_index, name in enumerate(self.model.geom_names):
            if not isinstance(name, str) or not name.startswith("ur10e_"):
                continue
            for other_index in query.contacting_geoms(geom_index):
                other = self.model.geom_names[int(other_index)]
                if isinstance(other, str) and other.startswith("light_switch_"):
                    self._switch_contact_seen = True
                    if self._first_switch_contact_pair is None:
                        self._first_switch_contact_pair = (name, other)
                    return False
        return True

    def _observation_pair(self) -> tuple[dict[str, Any], dict[str, Any]]:
        frames = {
            role: self._capture_frame(role, camera)
            for role, camera in self._cameras.items()
        }
        state = self._robot_state()
        observation = {
            "frames": frames,
            "state": state,
            "contact_point_tcp_m": self._gripper_contact_point_tcp.tolist(),
            "contact_wrench": self.read_contact_wrench(
                expected_episode_id=self._episode_id
            ),
        }
        return observation, {"task_status": self._task_status()}

    def _capture_frame(self, role: str, camera_model: Any) -> dict[str, Any]:
        self.render_app.sync(self.data, wait=True)
        camera = self.render_app.get_camera(camera_model.index)
        if camera is None:
            raise RuntimeError(f"simulated {role} RGB camera is unavailable")
        capture = camera.capture()
        for _ in range(10):
            self.render_app.sync(self.data, wait=True)
            if capture.state != "pending":
                break
        if capture.state != "done":
            raise RuntimeError(
                f"simulated {role} RGB capture ended in state {capture.state}"
            )
        image = capture.take_image()
        if image is None:
            raise RuntimeError(f"simulated {role} RGB camera returned no image")
        pixels = np.asarray(image.pixels, dtype=np.uint8)
        width, height = self._camera_configs[role]["entity"]["resolution_px"]
        if (
            pixels.shape[:2] != (height, width)
            or pixels.ndim != 3
            or pixels.shape[2] not in (3, 4)
        ):
            raise RuntimeError(
                f"simulated {role} RGB frame has unexpected shape {pixels.shape}"
            )
        return {
            "rgb": np.ascontiguousarray(pixels[:, :, :3]),
            "width": int(width),
            "height": int(height),
            "timestamp_ns": time.time_ns(),
            "intrinsics": self._camera_configs[role]["intrinsics"].copy(),
            "T_base_camera": self._camera_pose_base_optical(camera_model),
            "calibration_id": self._camera_configs[role]["calibration_id"],
        }

    def _camera_pose_base_optical(self, camera: Any) -> np.ndarray:
        camera_pose_world = pose_matrix(
            self.model.get_camera_poses(self.data)[camera.index]
        )
        camera_pose_world[:3, :3] = camera_pose_world[:3, :3] @ OPTICAL_TO_MOTRIX
        return np.linalg.inv(self._base_pose_world()) @ camera_pose_world

    def _robot_state(self) -> dict[str, Any]:
        positions, velocities = read_joint_state(self.model, self.data, ROBOT_ID)
        gripper_position_rad = (
            sum(
                float(
                    self.model.get_joint(
                        f"ur10e_gemini336_wrist_robotiq_{side}_driver_joint"
                    ).get_dof_pos(self.data)[0]
                )
                for side in ("right", "left")
            )
            / 2.0
        )
        gripper_actuator_index = self.model.get_actuator_index(
            "ur10e_gemini336_wrist_robotiq_fingers_actuator"
        )
        if gripper_actuator_index is None:
            raise RuntimeError("UR10e Robotiq finger actuator is unavailable")
        return {
            "tcp_pose": self._tcp_pose_base().tolist(),
            "joint_positions": list(positions),
            "joint_velocities": list(velocities),
            "timestamp_ns": time.time_ns(),
            "gripper_position": float(np.clip(gripper_position_rad / 0.8, 0.0, 1.0)),
            "gripper_command": float(self.data.actuator_ctrls[gripper_actuator_index])
            / 255.0,
            "sim_time_s": self._sim_time_s,
        }


class PrivateURSwitchEnv:
    """Session-private scene versions with explicit instance-scoped RPCs."""

    def __init__(self, instance_id: str) -> None:
        if not instance_id or len(instance_id) > 128:
            raise ValueError("private simulator instance ID is invalid")
        self.instance_id = instance_id
        self._lock = threading.RLock()
        self._env = URSwitchEnv(
            headless=True,
            private_switch_pose_free=True,
            private_camera_mounts=self._make_private_camera_mounts(),
        )
        self._version: str | None = None
        self._step: int | None = None
        self._cameras: dict[str, dict[str, Any]] = {}
        self._joints: dict[str, tuple[float, ...]] = {}
        self._tcp_offsets: dict[str, tuple[float, ...]] = {}
        self._switch_pose: tuple[tuple[float, ...], tuple[float, ...]] | None = None
        self._rocker_angle: float | None = None
        switch_body = self._env.model.get_body("light_switch_socket")
        if switch_body is None:
            raise RuntimeError("Private scene is missing the socket root body")
        nominal_switch_world = pose_matrix(
            np.asarray(switch_body.get_pose(self._env.data), dtype=np.float64)
        )
        nominal_switch_base = np.linalg.inv(self._env._base_pose_world()) @ (
            nominal_switch_world
        )
        nominal_pose = pose_xyzw(nominal_switch_base)
        self._nominal_switch_pose = (nominal_pose[:3], nominal_pose[3:])
        self._nominal_rocker_angle = self._env._switch_angle_rad()

    @staticmethod
    def _make_private_camera_mounts() -> tuple[mx.msd.World, ...]:
        mounts: list[mx.msd.World] = []
        for role in ("overview", "wrist"):
            camera = mx.msd.Camera(
                name=f"private_capture_{role}",
                position=(0.0, 0.0, 0.0),
                orientation=(0.0, 0.0, 0.0, 1.0),
                position_track=mx.msd.PositionTrack.FixedLocal,
                rotation_track=mx.msd.RotationTrack.FixedLocal,
                fovy=45.0,
                resolution_x=640,
                resolution_y=480,
            )
            link = mx.msd.Link()
            link.name = f"private_capture_mount_{role}"
            inertial = mx.msd.Inertia()
            inertial.mass = 0.001
            inertial.diag_inertia = np.full(3, 1e-6, dtype=np.float32)
            link.inertial = inertial
            link.cameras.append(camera)
            body = mx.msd.Body()
            body.link = link
            body.free = mx.msd.FreeJoint()
            world = mx.msd.World()
            world.hierarchy.bodies.append(body)
            mounts.append(world)
        return tuple(mounts)

    @staticmethod
    def _finite_vector(value: object, size: int, label: str) -> tuple[float, ...]:
        array = np.asarray(value, dtype=np.float64)
        if array.shape != (size,) or not np.isfinite(array).all():
            raise ValueError(f"{label} must contain {size} finite values")
        return tuple(float(item) for item in array)

    def _check_instance(self, instance_id: str) -> None:
        if instance_id != self.instance_id:
            raise ValueError("private simulator instance ID does not match")

    def _check_version(self, instance_id: str, version: str) -> None:
        self._check_instance(instance_id)
        if not isinstance(version, str) or version != self._version:
            raise ValueError(
                "private scene version is stale or belongs to another instance"
            )

    def _validate_alignment_cameras(
        self, cameras: dict[str, dict[str, Any]]
    ) -> dict[str, dict[str, Any]]:
        if set(cameras) != {"overview", "wrist"}:
            raise ValueError("cameras must include overview and wrist")
        parsed_cameras: dict[str, dict[str, Any]] = {}
        for role, camera in cameras.items():
            width, height = camera.get("width"), camera.get("height")
            intrinsics = np.asarray(camera.get("intrinsics"), dtype=np.float64)
            transform = np.asarray(camera.get("T_base_camera"), dtype=np.float64)
            calibration_id = camera.get("calibration_id")
            if (
                type(width) is not int
                or type(height) is not int
                or width <= 0
                or height <= 0
            ):
                raise ValueError(f"{role} camera dimensions must be positive integers")
            if (
                intrinsics.shape != (3, 3)
                or not np.isfinite(intrinsics).all()
                or abs(np.linalg.det(intrinsics)) < 1e-12
            ):
                raise ValueError(
                    f"{role} intrinsics must be a finite invertible 3x3 matrix"
                )
            if (
                transform.shape != (4, 4)
                or not np.isfinite(transform).all()
                or not np.allclose(transform[3], [0, 0, 0, 1])
            ):
                raise ValueError(
                    f"{role} camera pose must be a finite rigid 4x4 transform"
                )
            if not isinstance(calibration_id, str) or not calibration_id:
                raise ValueError(f"{role} calibration ID is required")
            if (
                abs(float(intrinsics[0, 1])) > 1e-9
                or abs(float(intrinsics[1, 0])) > 1e-9
                or not np.allclose(intrinsics[2], [0.0, 0.0, 1.0])
                or intrinsics[0, 0] <= 0.0
                or intrinsics[1, 1] <= 0.0
            ):
                raise ValueError(
                    f"{role} intrinsics must be a zero-skew pinhole matrix"
                )
            rotation = transform[:3, :3]
            if not np.allclose(
                rotation.T @ rotation, np.eye(3), atol=1e-5
            ) or not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-5):
                raise ValueError(
                    f"{role} camera rotation must be proper and orthonormal"
                )
            parsed_cameras[role] = {
                "width": width,
                "height": height,
                "intrinsics": intrinsics,
                "T_base_camera": transform,
                "calibration_id": calibration_id,
            }
        return parsed_cameras

    @staticmethod
    def _box_surface_points(
        center: np.ndarray, half_size: np.ndarray, samples_per_axis: int = 8
    ) -> np.ndarray:
        """Return a regular sample of each box face in its local frame."""
        ranges = [
            np.linspace(-half_size[index], half_size[index], samples_per_axis)
            for index in range(3)
        ]
        points: list[np.ndarray] = []
        for fixed_axis in range(3):
            varying_axes = [axis for axis in range(3) if axis != fixed_axis]
            for sign in (-1.0, 1.0):
                for first in ranges[varying_axes[0]]:
                    for second in ranges[varying_axes[1]]:
                        point = center.copy()
                        point[fixed_axis] += sign * half_size[fixed_axis]
                        point[varying_axes[0]] += first
                        point[varying_axes[1]] += second
                        points.append(point)
        return np.asarray(points, dtype=np.float64)

    def _asset_geometry(self) -> tuple[list[list[float]], list[dict[str, Any]]]:
        """Sample housing and articulated rocker boxes in the actual asset frames."""
        asset = TASK_SCENE_PATH.parent / "../../assets/objects/socket/socket.xml"
        root = ET.parse(asset.resolve()).getroot()
        housing: list[np.ndarray] = []
        for geom in root.findall(".//body[@name='socket']/geom"):
            if not geom.attrib.get("name", "").startswith("C_socket_main"):
                continue
            center = np.fromstring(geom.attrib["pos"], sep=" ")
            half = np.fromstring(geom.attrib["size"], sep=" ")
            housing.append(self._box_surface_points(center, half))
        switch_geom = root.find(
            ".//body[@name='B_socket_switch']/geom[@name='C_socket_switch']"
        )
        if switch_geom is None:
            raise RuntimeError("socket asset is missing the rocker collision geometry")
        center = np.fromstring(switch_geom.attrib["pos"], sep=" ")
        half = np.fromstring(switch_geom.attrib["size"], sep=" ")
        socket_root_name = "light_switch_socket"
        socket_root = next(
            (link for link in self._env.model.links if link.name == socket_root_name),
            None,
        )
        if socket_root is None:
            raise RuntimeError("private scene is missing the socket root link")
        root_index = socket_root.index
        rocker_index = self._env._links[SWITCH_LINK]
        rocker_joint = self._env.model.get_joint("light_switch_JNT_socket_switch")
        if rocker_joint is None:
            raise RuntimeError("private scene is missing the rocker joint")
        initial_data = self._env._clone_data()
        root_pose_world = pose_matrix(
            self._env.model.get_link_poses(initial_data)[root_index]
        )
        front_face = np.asarray(
            [
                [x, center[1] - half[1], z]
                for x in np.linspace(-half[0], half[0], 16)
                for z in np.linspace(-half[2], half[2], 16)
            ],
            dtype=np.float64,
        )
        surfaces = []
        for angle in (-0.066323, 0.066323):
            sample_data = self._env._clone_data()
            rocker_joint.set_dof_pos(sample_data, [angle])
            mx.forward_kinematic(self._env.model, sample_data)
            rocker_pose_world = pose_matrix(
                self._env.model.get_link_poses(sample_data)[rocker_index]
            )
            points_rocker = front_face
            homogeneous = np.column_stack((points_rocker, np.ones(len(points_rocker))))
            points_root = (
                np.linalg.inv(root_pose_world) @ rocker_pose_world @ homogeneous.T
            ).T[:, :3]
            surfaces.append(
                {"angle_rad": angle, "points_local_m": points_root.tolist()}
            )
        return np.vstack(housing).tolist(), surfaces

    def inspect(
        self,
        *,
        instance_id: str,
        version: str | None = None,
        entities: list[str] | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            self._check_instance(instance_id)
            if version is None:
                housing, rocker_surfaces = self._asset_geometry()
                _, task_scene, _ = load_effective_scene()
                entities = task_scene["entities"]
                switch_entity = next(
                    entity for entity in entities if entity.get("id") == "light_switch"
                )
                initial_switch_off_angle = switch_entity["initial_joint_position_rad"]
                default_pose = self._env._sample_switch_pose(0)
                default_pose_base = pose_xyzw(
                    np.linalg.inv(self._env._base_pose_world())
                    @ pose_matrix(np.asarray([*default_pose[0], *default_pose[1]]))
                )
                return {
                    "instance_id": self.instance_id,
                    "geometry": {
                        "initial_switch_off_angle_rad": initial_switch_off_angle,
                        "nominal_switch_pose_base": default_pose_base.tolist(),
                        "tabletop_normal_base": (
                            np.linalg.inv(self._env._base_pose_world())[:3, :3]
                            @ np.asarray([0.0, 0.0, 1.0])
                        ).tolist(),
                        "housing_points_local_m": housing,
                        "rocker_surfaces": rocker_surfaces,
                    },
                }
            self._check_version(instance_id, version)
            result: dict[str, Any] = {
                "instance_id": self.instance_id,
                "version": version,
                "step": self._step,
                "switch_pose_base": [*self._switch_pose[0], *self._switch_pose[1]],
                "rocker_angle_rad": self._rocker_angle,
            }
            allowed = {"switch", "rocker", "robots", "contacts"}
            if entities is not None and any(name not in allowed for name in entities):
                raise ValueError("private inspect requested an unsupported entity")
            result["entities"] = entities or sorted(allowed)
            if "rocker" in result["entities"]:
                result["rocker_contact_geometry"] = None
                if self._rocker_angle is not None:
                    point_base, normal_base = self._env._compute_rocker_plane_base()
                    result["rocker_contact_geometry"] = {
                        "point_base_m": point_base.tolist(),
                        "outward_normal_base": normal_base.tolist(),
                    }
            if "robots" in result["entities"]:
                result["joint_positions"] = self._joints
                result["tcp_offsets"] = self._tcp_offsets
            return result

    def apply_alignment(
        self,
        *,
        instance_id: str,
        step: int,
        joint_positions: dict[str, object],
        tcp_offsets: dict[str, object],
        cameras: dict[str, dict[str, Any]],
        switch_pose_base: object,
        rocker_angle_rad: float | None,
    ) -> dict[str, Any]:
        with self._lock:
            self._check_instance(instance_id)
            if type(step) is not int or step < 0:
                raise ValueError("private alignment step must be nonnegative")
            if set(joint_positions) != set(ROBOT_IDS):
                raise ValueError("joint_positions must include ur10e and ur3e")
            if set(tcp_offsets) != set(ROBOT_IDS):
                raise ValueError("tcp_offsets must include ur10e and ur3e")
            joints = {
                name: self._finite_vector(value, 6, f"{name} joint positions")
                for name, value in joint_positions.items()
            }
            offsets = {
                name: self._finite_vector(value, 6, f"{name} TCP offset")
                for name, value in tcp_offsets.items()
            }
            parsed_cameras = self._validate_alignment_cameras(cameras)
            pose = self._finite_vector(switch_pose_base, 7, "switch_pose_base")
            if abs(float(np.linalg.norm(pose[3:])) - 1.0) > 1e-3:
                raise ValueError("switch pose quaternion must be normalized xyzw")
            if rocker_angle_rad is not None and (
                type(rocker_angle_rad) not in (int, float)
                or not math.isfinite(rocker_angle_rad)
                or abs(rocker_angle_rad) > 0.066323
            ):
                raise ValueError(
                    "rocker angle must be null or within the asset limits in radians"
                )
            self._ensure_private_scene()
            staged_data = self._env._clone_data()
            self._set_private_state(
                joints,
                parsed_cameras,
                (pose[:3], pose[3:]),
                rocker_angle_rad
                if rocker_angle_rad is not None
                else self._nominal_rocker_angle,
                staged_data,
            )
            self._env.render_app.sync(staged_data, wait=True)
            self._env.data = staged_data
            self._step = step
            self._joints = joints
            self._tcp_offsets = offsets
            self._cameras = parsed_cameras
            self._switch_pose = (pose[:3], pose[3:])
            self._rocker_angle = rocker_angle_rad
            self._version = uuid4().hex
            return {
                "instance_id": self.instance_id,
                "version": self._version,
                "step": step,
            }

    def render(
        self, *, instance_id: str, version: str, view: str | dict[str, Any]
    ) -> dict[str, Any]:
        with self._lock:
            self._check_version(instance_id, version)
            if isinstance(view, str):
                if view not in self._cameras:
                    raise ValueError("view must select overview or wrist")
                requested = self._cameras[view]
                camera_name = f"private_capture_{view}"
                render_env = self._env
                owned_env = False
            elif isinstance(view, dict):
                requested = self._validate_render_camera(view)
                camera_name = "private_capture_custom"
                cameras = tuple(
                    self._make_render_camera(role, camera)
                    for role, camera in self._cameras.items()
                ) + (self._make_render_camera("custom", requested),)
                render_env = URSwitchEnv(
                    headless=True,
                    private_joint_positions=self._joints,
                    private_switch_pose_base=self._switch_pose,
                    private_rocker_angle_rad=self._rocker_angle,
                    private_cameras=cameras,
                )
                owned_env = True
            else:
                raise TypeError("view must be a camera name or calibration mapping")
            try:
                camera = render_env._private_camera_models[camera_name]
                render_env.render_app.sync(render_env.data, wait=True)
                capture = render_env.render_app.get_camera(camera.index).capture()
                for _ in range(10):
                    render_env.render_app.sync(render_env.data, wait=True)
                    if capture.state != "pending":
                        break
                if capture.state != "done":
                    raise RuntimeError(
                        f"private camera capture ended in state {capture.state}"
                    )
                image = capture.take_image()
                if image is None:
                    raise RuntimeError("private renderer returned no image")
                native = np.asarray(image.pixels, dtype=np.uint8)[:, :, :3]
                output = self._resample_camera(
                    native,
                    requested["intrinsics"],
                    requested["width"],
                    requested["height"],
                )
            finally:
                if owned_env:
                    render_env.shutdown()
            frame = {
                "rgb": output,
                "width": requested["width"],
                "height": requested["height"],
                "intrinsics": requested["intrinsics"],
                "T_base_camera": requested["T_base_camera"],
                "calibration_id": requested["calibration_id"],
            }
            return {"instance_id": self.instance_id, "version": version, "frame": frame}

    def preview(
        self,
        *,
        instance_id: str,
        joint_positions: dict[str, object],
        cameras: dict[str, dict[str, Any]],
        view: str,
        switch_pose_base: object | None = None,
        rocker_angle_rad: float | None = None,
    ) -> dict[str, Any]:
        """Render a nominal or candidate pose without publishing scene state."""
        with self._lock:
            self._check_instance(instance_id)
            if set(joint_positions) != set(ROBOT_IDS):
                raise ValueError("joint_positions must include ur10e and ur3e")
            joints = {
                name: self._finite_vector(value, 6, f"{name} joint positions")
                for name, value in joint_positions.items()
            }
            parsed_cameras = self._validate_alignment_cameras(cameras)
            if view not in parsed_cameras:
                raise ValueError("view must select overview or wrist")
            pose: tuple[tuple[float, ...], tuple[float, ...]] | None = None
            if switch_pose_base is not None:
                values = self._finite_vector(switch_pose_base, 7, "switch_pose_base")
                if abs(float(np.linalg.norm(values[3:])) - 1.0) > 1e-3:
                    raise ValueError("switch pose quaternion must be normalized xyzw")
                pose = (values[:3], values[3:])
            if rocker_angle_rad is not None and (
                type(rocker_angle_rad) not in (int, float)
                or not math.isfinite(rocker_angle_rad)
                or abs(rocker_angle_rad) > 0.066323
            ):
                raise ValueError(
                    "rocker angle must be null or within the asset limits in radians"
                )

            self._ensure_private_scene()
            requested = parsed_cameras[view]
            preview_data = self._env._clone_data()
            try:
                self._set_private_state(
                    joints,
                    parsed_cameras,
                    pose if pose is not None else self._nominal_switch_pose,
                    rocker_angle_rad
                    if rocker_angle_rad is not None
                    else self._nominal_rocker_angle,
                    preview_data,
                )
                camera = self._env._private_camera_models[f"private_capture_{view}"]
                self._env.render_app.sync(preview_data, wait=True)
                capture = self._env.render_app.get_camera(camera.index).capture()
                for _ in range(10):
                    self._env.render_app.sync(preview_data, wait=True)
                    if capture.state != "pending":
                        break
                if capture.state != "done":
                    raise RuntimeError(
                        f"private camera capture ended in state {capture.state}"
                    )
                image = capture.take_image()
                if image is None:
                    raise RuntimeError("private renderer returned no image")
                native = np.asarray(image.pixels, dtype=np.uint8)[:, :, :3]
                output = self._resample_camera(
                    native,
                    requested["intrinsics"],
                    requested["width"],
                    requested["height"],
                )
            finally:
                self._env.render_app.sync(self._env.data, wait=True)
            frame = {
                "rgb": output,
                "width": requested["width"],
                "height": requested["height"],
                "intrinsics": requested["intrinsics"],
                "T_base_camera": requested["T_base_camera"],
                "calibration_id": requested["calibration_id"],
            }
            return {"instance_id": self.instance_id, "frame": frame}

    def _ensure_private_scene(self) -> None:
        if set(self._env._private_camera_models) != {
            "private_capture_overview",
            "private_capture_wrist",
        }:
            raise RuntimeError("Private scene camera mounts are incomplete")

    def _set_private_state(
        self,
        joints: dict[str, tuple[float, ...]],
        cameras: dict[str, dict[str, Any]],
        switch_pose: tuple[tuple[float, ...], tuple[float, ...]] | None,
        rocker_angle_rad: float | None,
        data: mx.SceneData,
    ) -> None:
        for robot_id, positions in joints.items():
            for joint_name, position in zip(JOINT_NAMES, positions, strict=True):
                joint = self._env.model.get_joint(f"{robot_id}_{joint_name}")
                if joint is None:
                    raise RuntimeError(f"Missing joint {robot_id}_{joint_name}")
                joint.set_dof_pos(data, [position])
        data.set_dof_vel(np.zeros_like(np.asarray(data.dof_vel)))
        if switch_pose is not None:
            switch_body = self._env.model.get_body("light_switch_socket")
            if switch_body is None or switch_body.floatingbase is None:
                raise RuntimeError("Private switch pose joint is missing")
            switch_world = self._env._base_pose_world() @ pose_matrix(
                np.asarray([*switch_pose[0], *switch_pose[1]], dtype=np.float64)
            )
            switch_body.set_dof_pos(
                data,
                [*pose_xyzw(switch_world), self._env._switch_angle_rad()],
            )
        if rocker_angle_rad is not None:
            rocker_joint = self._env.model.get_joint("light_switch_JNT_socket_switch")
            if rocker_joint is None:
                raise RuntimeError("Private rocker joint is missing")
            rocker_joint.set_dof_pos(data, [rocker_angle_rad])
        for role, config in cameras.items():
            replacement = self._make_render_camera(role, config)
            mount = self._env.model.get_body(f"private_capture_mount_{role}")
            if mount is None or mount.floatingbase is None:
                raise RuntimeError(f"Private {role} camera mount is missing")
            mount.set_dof_pos(
                data,
                [*replacement.position, *replacement.orientation],
            )
        mx.forward_kinematic(self._env.model, data)

    def _validate_render_camera(self, view: dict[str, Any]) -> dict[str, Any]:
        width, height = view.get("width"), view.get("height")
        intrinsics = np.asarray(view.get("intrinsics"), dtype=np.float64)
        transform = np.asarray(view.get("T_base_camera"), dtype=np.float64)
        calibration_id = view.get("calibration_id")
        if (
            type(width) is not int
            or type(height) is not int
            or width <= 0
            or height <= 0
        ):
            raise ValueError("render camera dimensions must be positive integers")
        if (
            intrinsics.shape != (3, 3)
            or not np.isfinite(intrinsics).all()
            or abs(np.linalg.det(intrinsics)) < 1e-12
        ):
            raise ValueError("render camera intrinsics must be finite and invertible")
        if np.any(np.diag(intrinsics)[:2] <= 0) or not np.allclose(
            intrinsics[2], [0, 0, 1]
        ):
            raise ValueError(
                "render camera intrinsics must be a pinhole matrix with positive focal lengths"
            )
        if (
            transform.shape != (4, 4)
            or not np.isfinite(transform).all()
            or not np.allclose(transform[3], [0, 0, 0, 1])
        ):
            raise ValueError(
                "render camera pose must be a finite homogeneous 4x4 transform"
            )
        if not isinstance(calibration_id, str) or not calibration_id:
            raise ValueError("render camera calibration ID is required")
        return {
            "width": width,
            "height": height,
            "intrinsics": intrinsics,
            "T_base_camera": transform,
            "calibration_id": calibration_id,
        }

    def _make_render_camera(self, role: str, config: dict[str, Any]) -> mx.msd.Camera:
        base_to_optical = config["T_base_camera"]
        optical_to_motrix = np.eye(4)
        optical_to_motrix[:3, :3] = OPTICAL_TO_MOTRIX_CAMERA
        base_to_motrix = base_to_optical @ optical_to_motrix
        world_to_base = self._env._base_pose_world()
        world_to_motrix = world_to_base @ base_to_motrix
        pose = pose_xyzw(world_to_motrix)
        width, height = config["width"], config["height"]
        fovy = math.degrees(
            2.0 * math.atan(height / (2.0 * config["intrinsics"][1, 1]))
        )
        return mx.msd.Camera(
            name=f"private_capture_{role}",
            position=np.asarray(pose[:3], dtype=np.float32),
            orientation=np.asarray(pose[3:], dtype=np.float32),
            position_track=mx.msd.PositionTrack.FixedWorld,
            rotation_track=mx.msd.RotationTrack.FixedWorld,
            fovy=fovy,
            resolution_x=width,
            resolution_y=height,
        )

    @staticmethod
    def _resample_camera(
        native: np.ndarray, intrinsics: np.ndarray, width: int, height: int
    ) -> np.ndarray:
        native_height, native_width = native.shape[:2]
        focal = native_height / (2.0 * math.tan(math.radians(45.0) / 2.0))
        native_intrinsics = np.asarray(
            [
                [focal, 0.0, native_width / 2.0],
                [0.0, focal, native_height / 2.0],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        mapping = native_intrinsics @ np.linalg.inv(intrinsics)
        rows, cols = np.indices((height, width), dtype=np.float64)
        pixels = mapping @ np.stack(
            (cols.ravel(), rows.ravel(), np.ones(width * height))
        )
        source_x = (
            np.rint(pixels[0] / pixels[2]).astype(np.int64).reshape(height, width)
        )
        source_y = (
            np.rint(pixels[1] / pixels[2]).astype(np.int64).reshape(height, width)
        )
        valid = (
            (source_x >= 0)
            & (source_x < native_width)
            & (source_y >= 0)
            & (source_y < native_height)
        )
        result = np.zeros((height, width, 3), dtype=np.uint8)
        result[valid] = native[source_y[valid], source_x[valid]]
        return result

    @staticmethod
    def _sample_pad_switch_clearance(env: URSwitchEnv) -> float | None:
        pads = [
            geom
            for geom in env.model.geoms
            if isinstance(geom, mx.GeomCuboid)
            and isinstance(geom.name, str)
            and geom.name.startswith("ur10e_gemini336_wrist_robotiq_")
            and (geom.name.endswith("pad1") or geom.name.endswith("pad2"))
        ]
        switches = [
            geom
            for geom in env.model.geoms
            if isinstance(geom, mx.GeomCuboid)
            and isinstance(geom.name, str)
            and geom.name.startswith("light_switch_C_")
        ]
        if not pads or not switches:
            return None
        minimum = math.inf
        for pad in pads:
            pad_pose = pose_matrix(np.asarray(pad.get_pose(env.data), dtype=np.float64))
            pad_extent = np.abs(pad_pose[:3, :3]) @ np.asarray(
                pad.half_extents, dtype=np.float64
            )
            for switch in switches:
                switch_pose = pose_matrix(
                    np.asarray(switch.get_pose(env.data), dtype=np.float64)
                )
                switch_extent = np.abs(switch_pose[:3, :3]) @ np.asarray(
                    switch.half_extents, dtype=np.float64
                )
                separation = np.maximum(
                    np.abs(pad_pose[:3, 3] - switch_pose[:3, 3])
                    - pad_extent
                    - switch_extent,
                    0.0,
                )
                minimum = min(minimum, float(np.linalg.norm(separation)))
        return minimum if math.isfinite(minimum) else None

    def rollout(
        self, *, instance_id: str, version: str, targets: list[object]
    ) -> dict[str, Any]:
        with self._lock:
            self._check_version(instance_id, version)
            if not isinstance(targets, list) or not targets or len(targets) > 8:
                raise ValueError(
                    "rollout targets must contain between one and eight poses"
                )
            initial_angle = self._rocker_angle
            if initial_angle is None:
                raise ValueError("rollout requires an observed rocker angle")
            env = URSwitchEnv(
                headless=True,
                private_joint_positions=self._joints,
                private_switch_pose_base=self._switch_pose,
                private_rocker_angle_rad=initial_angle,
            )
            try:
                movements = []
                reachable = True
                contacts = []
                clearances: list[float] = []

                def sample_clearance(_step: int) -> None:
                    value = self._sample_pad_switch_clearance(env)
                    if value is not None:
                        clearances.append(value)

                sample_clearance(0)
                for target in targets:
                    active_pose = np.asarray(
                        self._finite_vector(target, 7, "TCP target"), dtype=np.float64
                    )
                    if abs(float(np.linalg.norm(active_pose[3:])) - 1.0) > 1e-3:
                        raise ValueError("target quaternion must be normalized xyzw")
                    offset = np.asarray(
                        pose_xyzw_from_translation_rotvec(
                            np.asarray(self._tcp_offsets["ur10e"], dtype=np.float64)
                        ),
                        dtype=np.float64,
                    )
                    target_matrix = pose_matrix(active_pose)
                    tcp_matrix = target_matrix @ np.linalg.inv(pose_matrix(offset))
                    result = env._move_to(
                        target_pose=pose_xyzw(tcp_matrix).tolist(),
                        expected_episode_id=env._episode_id,
                        on_waypoint=None,
                        on_step=sample_clearance,
                    )
                    sample_clearance(round(env._sim_time_s / TIMESTEP_S))
                    movements.append(result)
                    contacts.append(env._first_switch_contact_pair)
                    if result.get("status") != "reached":
                        reachable = False
                        break
                return {
                    "instance_id": self.instance_id,
                    "version": version,
                    "candidate_id": uuid4().hex,
                    "movements": movements,
                    "reachable": reachable,
                    "min_clearance_m": min(clearances) if clearances else None,
                    "clearance_scope": "gripper_pad_to_switch_aabb_lower_bound",
                    "min_clearance_reason": None
                    if clearances
                    else "Robotiq pad or switch cuboid geometry was unavailable",
                    "contacts": contacts,
                    "terminal": {
                        "tcp_pose": pose_xyzw(
                            pose_matrix(env._tcp_pose_base())
                            @ pose_matrix(
                                pose_xyzw_from_translation_rotvec(
                                    np.asarray(
                                        self._tcp_offsets["ur10e"], dtype=np.float64
                                    )
                                )
                            )
                        ).tolist(),
                        "rocker_angle_rad": env._switch_angle_rad(),
                        "rocker_angle_source": "simulation_prediction_from_aligned_measurement",
                    },
                }
            finally:
                env.shutdown()

    def private_dispatch(self, method: str, kwargs: dict[str, Any]) -> Any:
        handlers = {
            "private.inspect": self.inspect,
            "private.apply_alignment": self.apply_alignment,
            "private.render": self.render,
            "private.preview": self.preview,
            "private.rollout": self.rollout,
        }
        handler = handlers.get(method)
        if handler is None:
            raise ValueError(f"unknown private RPC method: {method!r}")
        return handler(**kwargs)

    def shutdown(self) -> None:
        self._env.shutdown()


class _NumpyEncoder(json.JSONEncoder):
    def default(self, value: Any) -> Any:
        if isinstance(value, np.ndarray):
            return {
                "__ndarray__": base64.b64encode(value.tobytes()).decode("ascii"),
                "dtype": str(value.dtype),
                "shape": list(value.shape),
            }
        if isinstance(value, np.generic):
            return value.item()
        return super().default(value)


def _decode(value: Any) -> Any:
    if isinstance(value, dict):
        if "__ndarray__" in value and set(value) <= {"__ndarray__", "dtype", "shape"}:
            raw = base64.b64decode(value["__ndarray__"])
            return (
                np.frombuffer(raw, dtype=value["dtype"]).reshape(value["shape"]).copy()
            )
        return {key: _decode(item) for key, item in value.items()}
    if isinstance(value, list):
        return [_decode(item) for item in value]
    return value


def make_handler(env: URSwitchEnv | PrivateURSwitchEnv):
    from http.server import BaseHTTPRequestHandler

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, _format: str, *_args: Any) -> None:
            return

        def do_GET(self) -> None:
            if self.path != "/healthz":
                self.send_response(404)
                self.end_headers()
                return
            self._respond({"ok": True, "result": {"status": "ok"}})

        def do_POST(self) -> None:
            if self.path != "/call":
                self.send_response(404)
                self.end_headers()
                return
            try:
                request = json.loads(
                    self.rfile.read(int(self.headers.get("Content-Length", 0)))
                )
                method = request["method"]
                args = tuple(_decode(request.get("args", [])))
                kwargs = _decode(request.get("kwargs", {}))
                result = self._dispatch(method, args, kwargs)
                response = {"ok": True, "result": result}
            except Exception as error:  # noqa: BLE001 - RPC boundary serializes task errors
                response = {"ok": False, "error": str(error), "traceback": ""}
            self._respond(response)

        def _dispatch(self, method: str, args: tuple, kwargs: dict[str, Any]) -> Any:
            if isinstance(env, PrivateURSwitchEnv):
                if method.startswith("private."):
                    return env.private_dispatch(method, kwargs)
                raise ValueError("private simulator only accepts private RPC methods")
            methods = {
                "env.get_env_meta": env.get_env_meta,
                "env.observe": env.observe,
                "env.read_contact_wrench": env.read_contact_wrench,
                "env.reset": env.reset,
                "env.move_to": env.move_to,
                "env.finalize_episode": env.finalize_episode,
                "env.request_stop": env.request_stop,
            }
            if env.recording_enabled:
                methods.update(
                    {
                        "env.start_recording": env.start_recording,
                        "env.record_event": env.record_event,
                        "env.finish_recording": env.finish_recording,
                    }
                )
            if method == "healthz":
                return {"status": "ok"}
            handler = methods.get(method)
            if handler is None:
                raise ValueError(f"unknown RPC method: {method!r}")
            return handler(*args, **kwargs)

        def _respond(self, response: dict[str, Any]) -> None:
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(json.dumps(response, cls=_NumpyEncoder).encode("utf-8"))

    return Handler


def run_smoke(
    output_path: Path, robot_state_snapshot: Path | None = None
) -> dict[str, Any]:
    env = URSwitchEnv(
        headless=True,
        start_preset="switch_approach",
        robot_state_snapshot=robot_state_snapshot,
    )
    try:
        observation, info = env.observe()
        point, normal = env._plane_base()
        approach = point + normal * APPROACH_OFFSET_M
        # Keep the current measured orientation and preserve the fixed task pose.
        actions = [point - normal * PRESS_OFFSET_M, approach]
        results = []
        for xyz in actions:
            current_pose = env._tcp_pose_base()
            target = np.r_[xyz, current_pose[3:]].tolist()
            result = env.move_to(
                target_pose=target,
                expected_episode_id=info["task_status"]["episode_id"],
            )
            results.append({"phase": info["task_status"]["phase"], "result": result})
            if not result.get("success"):
                break
            observation, info = env.observe()
        report = {
            "schema": "ursim.light_switch_env_smoke.v1",
            "episode_id": info["task_status"]["episode_id"],
            "motion_geometry": env._motion_geometry(),
            "actions": results,
            "task_status": info["task_status"],
            "switch_angle_rad": float(
                env.model.get_joint("light_switch_JNT_socket_switch").get_dof_pos(
                    env.data
                )[0]
            ),
            "switch_target_angle_rad": env._target_switch_angle(),
            "final_tcp_pose": env._tcp_pose_base().tolist(),
            "initial_camera_frames": {
                role: {
                    "rgb_shape": list(frame["rgb"].shape),
                    "width": frame["width"],
                    "height": frame["height"],
                    "timestamp_ns": frame["timestamp_ns"],
                    "calibration_id": frame["calibration_id"],
                    "T_base_camera": frame["T_base_camera"].tolist(),
                }
                for role, frame in observation["frames"].items()
            },
        }
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        return report
    finally:
        env.close()


def run_reset_check(
    output_path: Path, robot_state_snapshot: Path | None = None
) -> dict[str, Any]:
    env = URSwitchEnv(
        headless=True,
        robot_state_snapshot=robot_state_snapshot,
    )
    try:
        _, task_scene, _ = load_effective_scene()
        switch = entity_list(task_scene, "task scene")[0]
        randomization = mapping(
            switch["pose_randomization"], "light_switch.pose_randomization"
        )
        randomization_enabled = randomization["enabled"]
        first_observation, _ = env.reset(seed=317, gripper_command=1.0)
        first_robot_states = {
            robot_id: read_joint_state(env.model, env.data, robot_id)[0]
            for robot_id in ROBOT_IDS
        }
        first_camera_transforms = {
            role: frame["T_base_camera"]
            for role, frame in first_observation["frames"].items()
        }
        switch_link_index = env._links[SWITCH_LINK]
        first_switch_pose = np.asarray(
            env.model.get_link_poses(env.data)[switch_link_index], dtype=np.float64
        )

        _same_seed_observation, _ = env.reset(seed=317, gripper_command=1.0)
        same_seed_robot_states = {
            robot_id: read_joint_state(env.model, env.data, robot_id)[0]
            for robot_id in ROBOT_IDS
        }
        same_seed_switch_pose = np.asarray(
            env.model.get_link_poses(env.data)[env._links[SWITCH_LINK]],
            dtype=np.float64,
        )
        next_seed_observation, _ = env.reset(seed=318, gripper_command=1.0)
        next_seed_robot_states = {
            robot_id: read_joint_state(env.model, env.data, robot_id)[0]
            for robot_id in ROBOT_IDS
        }
        next_seed_camera_transforms = {
            role: frame["T_base_camera"]
            for role, frame in next_seed_observation["frames"].items()
        }
        next_seed_switch_pose = np.asarray(
            env.model.get_link_poses(env.data)[env._links[SWITCH_LINK]],
            dtype=np.float64,
        )
        actuator_index = env.model.get_actuator_index(GRIPPER_ACTUATOR)
        if actuator_index is None:
            raise RuntimeError("Simulation is missing the Robotiq position actuator")
        if float(env.data.actuator_ctrls[actuator_index]) != 255.0:
            raise RuntimeError("Reset did not set the gripper to its closed command")
        if (
            first_robot_states != same_seed_robot_states
            or first_robot_states != next_seed_robot_states
        ):
            raise RuntimeError("Reset changed the fixed dual-robot joint state")
        if not np.allclose(first_switch_pose, same_seed_switch_pose, atol=1e-9):
            raise RuntimeError("Identical seeds produced different switch poses")
        same_pose_across_seeds = np.allclose(
            first_switch_pose, next_seed_switch_pose, atol=1e-6
        )
        if randomization_enabled and same_pose_across_seeds:
            raise RuntimeError(
                "Different seeds did not change the randomized switch pose"
            )
        if not randomization_enabled and not same_pose_across_seeds:
            raise RuntimeError(
                "Reset changed the fixed switch pose while randomization is disabled"
            )
        if any(
            not np.allclose(
                first_camera_transforms[role],
                next_seed_camera_transforms[role],
                atol=1e-9,
            )
            for role in first_camera_transforms
        ):
            raise RuntimeError("Reset changed a camera transform")
        report = {
            "robot_state_snapshot": (
                str(robot_state_snapshot) if robot_state_snapshot is not None else None
            ),
            "robot_joint_positions_rad": first_robot_states,
            "same_seed_switch_pose": first_switch_pose.tolist(),
            "different_seed_switch_pose": next_seed_switch_pose.tolist(),
            "switch_randomization_enabled": randomization_enabled,
            "camera_transforms_stable": True,
            "gripper_command": 255,
        }
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        return report
    finally:
        env.close()


def serve(
    host: str,
    port: int,
    start_preset: str,
    robot_state_snapshot: Path | None = None,
    recording_dir: Path | None = None,
    private: bool = False,
    parent_watch: bool = False,
) -> None:
    from http.server import ThreadingHTTPServer

    if host.lower() != "localhost" and not ipaddress.ip_address(host).is_loopback:
        raise ValueError("URSim Env server only accepts loopback bind addresses")
    if private:
        if host not in {"127.0.0.1", "localhost", "::1"}:
            raise ValueError("private Env server only accepts loopback bind addresses")
        if port != 0:
            raise ValueError("private Env server requires port 0")
        if recording_dir is not None or robot_state_snapshot is not None:
            raise ValueError(
                "private Env mode does not accept recording or snapshot paths"
            )
        if not parent_watch:
            raise ValueError("private Env mode requires --parent-watch")
        instance_id = os.environ.get("RPENT_URSIM_INSTANCE_ID", "")
        if not instance_id:
            raise ValueError("RPENT_URSIM_INSTANCE_ID is required in private mode")
        env: URSwitchEnv | PrivateURSwitchEnv = PrivateURSwitchEnv(instance_id)
    else:
        env = URSwitchEnv(
            headless=True,
            start_preset=start_preset,
            robot_state_snapshot=robot_state_snapshot,
            recording_dir=recording_dir,
        )
    server = ThreadingHTTPServer((host, port), make_handler(env))
    server.daemon_threads = True
    address, bound_port = server.server_address
    print(f"UR light-switch Env ready at http://{address}:{bound_port}", flush=True)
    if parent_watch:

        def stop_when_parent_closes() -> None:
            while True:
                if not sys.stdin.read(1):
                    server.shutdown()
                    return

        threading.Thread(target=stop_when_parent_closes, daemon=True).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        env.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=6100)
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--reset-check", action="store_true")
    parser.add_argument(
        "--robot-state-snapshot",
        type=Path,
        help="JSON snapshot with measured q positions for UR10e and UR3e",
    )
    parser.add_argument(
        "--start-preset", choices=("workcell", "switch_approach"), default="workcell"
    )
    parser.add_argument(
        "--recording-dir",
        type=Path,
        help="controlled directory enabling model-run recording RPCs",
    )
    parser.add_argument("--private", action="store_true")
    parser.add_argument("--parent-watch", action="store_true")
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT
        / "outputs"
        / "ur_light_switch"
        / date.today().isoformat()
        / "env-smoke.json",
    )
    arguments = parser.parse_args()
    if arguments.smoke and arguments.reset_check:
        parser.error("--smoke and --reset-check cannot be used together")
    if arguments.smoke:
        print(
            json.dumps(
                run_smoke(arguments.output, arguments.robot_state_snapshot), indent=2
            ),
            flush=True,
        )
    elif arguments.reset_check:
        print(
            json.dumps(
                run_reset_check(arguments.output, arguments.robot_state_snapshot),
                indent=2,
            ),
            flush=True,
        )
    else:
        serve(
            arguments.host,
            arguments.port,
            arguments.start_preset,
            arguments.robot_state_snapshot,
            arguments.recording_dir,
            arguments.private,
            arguments.parent_watch,
        )


if __name__ == "__main__":
    main()
