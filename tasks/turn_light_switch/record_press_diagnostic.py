"""Record one failed or completed press attempt from the fixed task pre-pose.

The runner uses the task Env's online computed-torque controller, establishes the
50 mm pre-contact pose once, then writes exactly one press attempt to MCAP. It
stops after that attempt and records joint, torque, contact, TCP, and RGB data.

Example: .venv/bin/python -m tasks.turn_light_switch.record_press_diagnostic
"""

from __future__ import annotations

import argparse
import json
from datetime import date
from pathlib import Path
from typing import Any

import numpy as np

from scripts.record_dataset import (
    COMPRESSED_IMAGE_SCHEMA,
    IMAGE_SCHEMA,
    STATE_SCHEMA,
    encode_compressed_image_cdr,
    encode_rgb_png,
    json_bytes,
    open_mcap_episode,
    register_json_channel,
    robot_state_payload,
)
from scripts.transforms import quaternion_xyzw_to_matrix
from tasks.turn_light_switch.env_server import (
    APPROACH_OFFSET_M,
    PRESS_OFFSET_M,
    TIMESTEP_S,
    URSwitchEnv,
)
from tasks.turn_light_switch.scene_manifest import (
    entity_list,
    load_effective_scene,
    mapping,
)

ROOT = Path(__file__).resolve().parents[2]
TICK_NS = round(TIMESTEP_S * 1_000_000_000)
CAMERA_RATE_HZ = 30
EVENT_SCHEMA = b"""{
  "type": "object",
  "required": ["schema_version", "event_type", "step_index", "sim_time_ns", "data"],
  "properties": {
    "schema_version": {"const": "ursim.light_switch_press_event.v1"},
    "event_type": {"type": "string"},
    "step_index": {"type": "integer", "minimum": 0},
    "sim_time_ns": {"type": "integer", "minimum": 0},
    "data": {"type": "object"}
  }
}"""
CONTROL_SCHEMA = b"""{
  "type": "object",
  "required": ["schema_version", "robot_id", "step_index", "sim_time_ns", "control"],
  "properties": {
    "schema_version": {"const": "ursim.computed_torque_step.v1"},
    "robot_id": {"type": "string"},
    "step_index": {"type": "integer", "minimum": 0},
    "sim_time_ns": {"type": "integer", "minimum": 0},
    "control": {"type": "object"}
  }
}"""


def _all_contact_pairs(env: URSwitchEnv) -> list[list[str]]:
    query = env.model.get_contact_query(env.data)
    pairs: set[tuple[int, int, str, str]] = set()
    for geom_index, raw_name in enumerate(env.model.geom_names):
        name = raw_name if isinstance(raw_name, str) else f"geom:{geom_index}"
        for other_index in query.contacting_geoms(geom_index):
            other_index = int(other_index)
            raw_other = env.model.geom_names[other_index]
            other = raw_other if isinstance(raw_other, str) else f"geom:{other_index}"
            if geom_index == other_index:
                continue
            if geom_index < other_index:
                pairs.add((geom_index, other_index, name, other))
    return [[left_name, right_name] for _, _, left_name, right_name in sorted(pairs)]


def _write_event(
    writer: Any,
    channel_id: int,
    sequence: int,
    event_type: str,
    step_index: int,
    data: dict[str, Any],
) -> int:
    timestamp_ns = step_index * TICK_NS
    writer.add_message(
        channel_id,
        timestamp_ns,
        json_bytes(
            {
                "schema_version": "ursim.light_switch_press_event.v1",
                "event_type": event_type,
                "step_index": step_index,
                "sim_time_ns": timestamp_ns,
                "data": data,
            }
        ),
        timestamp_ns,
        sequence=sequence,
    )
    return sequence + 1


def _record_press(output_dir: Path, seed: int) -> dict[str, Any]:
    _, task_scene, _ = load_effective_scene()
    switch = entity_list(task_scene, "task scene")[0]
    randomization = mapping(switch["pose_randomization"], "pose_randomization")
    if randomization["enabled"]:
        raise ValueError(
            "press diagnostic requires switch randomization to be disabled"
        )

    output_dir.mkdir(parents=True, exist_ok=True)
    env = URSwitchEnv(headless=True)
    mcap_path = output_dir / "press-attempt.mcap"
    summary_path = output_dir / "press-summary.json"
    writer: Any | None = None
    try:
        _, info = env.reset(seed=seed, gripper_command=1.0)
        episode_id = info["task_status"]["episode_id"]
        start_pose = env._tcp_pose_base().copy()
        surface_point, surface_normal = env._fixed_surface_plane
        rotation = quaternion_xyzw_to_matrix(start_pose[3:])
        pre_pad_center = surface_point + surface_normal * APPROACH_OFFSET_M
        press_pad_center = surface_point - surface_normal * PRESS_OFFSET_M
        pre_pose = np.r_[
            pre_pad_center - rotation @ env._gripper_contact_point_tcp,
            start_pose[3:],
        ]
        press_pose = np.r_[
            press_pad_center - rotation @ env._gripper_contact_point_tcp,
            start_pose[3:],
        ]

        # Establish the contact-start state through the normal, validated Env path.
        pre_result = env.move_to(
            target_pose=pre_pose.tolist(), expected_episode_id=episode_id
        )
        pre_observation, pre_info = env.observe()
        if not pre_result.get("success"):
            raise RuntimeError(f"unrecorded pre-contact setup failed: {pre_result}")
        if pre_info["task_status"]["phase"] != "approach":
            raise RuntimeError(
                "pre-contact setup did not leave the task in approach phase"
            )

        press_start_global_step = round(env._sim_time_s / TIMESTEP_S)
        press_start_tcp = env._tcp_pose_base().tolist()
        switch_start_angle = float(
            env.model.get_joint("light_switch_JNT_socket_switch").get_dof_pos(env.data)[
                0
            ]
        )
        writer = open_mcap_episode(mcap_path)

        action_channel = register_json_channel(
            writer,
            "/task/press_action",
            "ursim.light_switch_press_event.v1",
            EVENT_SCHEMA,
        )
        task_channel = register_json_channel(
            writer,
            "/task/state",
            "ursim.light_switch_press_event.v1",
            EVENT_SCHEMA,
        )
        control_channels = {
            robot_id: register_json_channel(
                writer,
                f"/robots/{robot_id}/computed_torque",
                "ursim.computed_torque_step.v1",
                CONTROL_SCHEMA,
            )
            for robot_id in ("ur10e", "ur3e")
        }
        state_channels = {
            robot_id: register_json_channel(
                writer,
                f"/robots/{robot_id}/state",
                "ursim.robot_state.v1",
                STATE_SCHEMA,
            )
            for robot_id in ("ur10e", "ur3e")
        }
        compressed_schema_id = writer.register_schema(
            name="sensor_msgs/msg/CompressedImage",
            encoding="ros2msg",
            data=COMPRESSED_IMAGE_SCHEMA,
        )
        camera_channels: dict[str, tuple[int, int]] = {}
        for role, entity_id in (
            ("overview", "ur3e_gemini336_sim_camera"),
            ("wrist", "ur10e_gemini336_sim_camera"),
        ):
            prefix = f"/cameras/{entity_id}"
            info_channel = register_json_channel(
                writer,
                f"{prefix}/info",
                "ursim.camera_info.v1",
                b'{"type":"object"}',
            )
            meta_channel = register_json_channel(
                writer,
                f"{prefix}/rgb_meta",
                "ursim.image_frame.v1",
                IMAGE_SCHEMA,
            )
            image_channel = writer.register_channel(
                topic=f"{prefix}/rgb",
                message_encoding="cdr",
                schema_id=compressed_schema_id,
                metadata={"pixel_format": "rgb8", "compression": "png"},
            )
            camera_channels[role] = (meta_channel, image_channel)
            frame = pre_observation["frames"][role]
            writer.add_message(
                info_channel,
                0,
                json_bytes(
                    {
                        "schema_version": "ursim.camera_info.v1",
                        "entity_id": entity_id,
                        "role": role,
                        "resolution_px": [frame["width"], frame["height"]],
                        "intrinsics": np.asarray(frame["intrinsics"]).tolist(),
                        "T_base_camera": np.asarray(frame["T_base_camera"]).tolist(),
                        "calibration_id": frame["calibration_id"],
                        "pixel_format": "rgb8",
                    }
                ),
                0,
                sequence=0,
            )

        sequences: dict[str, int] = {"action": 0, "task": 0}
        sequences.update({f"state_{robot}": 0 for robot in state_channels})
        sequences.update({f"control_{robot}": 0 for robot in control_channels})
        sequences.update({"image_overview": 0, "image_wrist": 0})
        press_start_step = press_start_global_step

        def write_image(role: str, local_step: int) -> None:
            timestamp_ns = local_step * TICK_NS
            frame = env._capture_frame(role, env._cameras[role])
            meta_channel, image_channel = camera_channels[role]
            frame_sequence = sequences[f"image_{role}"]
            writer.add_message(
                meta_channel,
                timestamp_ns,
                json_bytes(
                    {
                        "schema_version": "ursim.image_frame.v1",
                        "entity_id": (
                            "ur3e_gemini336_sim_camera"
                            if role == "overview"
                            else "ur10e_gemini336_sim_camera"
                        ),
                        "frame_sequence": frame_sequence,
                        "sim_time_ns": timestamp_ns,
                        "step_index": local_step,
                        "width": frame["width"],
                        "height": frame["height"],
                        "pixel_format": "rgb8",
                        "T_base_camera": np.asarray(frame["T_base_camera"]).tolist(),
                        "calibration_id": frame["calibration_id"],
                    }
                ),
                timestamp_ns,
                sequence=frame_sequence,
            )
            writer.add_message(
                image_channel,
                timestamp_ns,
                encode_compressed_image_cdr(
                    encode_rgb_png(np.asarray(frame["rgb"], dtype=np.uint8)),
                    timestamp_ns,
                    "C",
                ),
                timestamp_ns,
                sequence=frame_sequence,
            )
            sequences[f"image_{role}"] += 1

        # Start the press episode at time zero from the real measured pre-pose.
        action_sequence = _write_event(
            writer,
            action_channel,
            sequences["action"],
            "cartesian_press_request",
            0,
            {
                "episode_id": episode_id,
                "expected_episode_id": episode_id,
                "target_pose_base_xyzw": press_pose.tolist(),
                "measured_start_pose_base_xyzw": press_start_tcp,
                "unrecorded_setup_action": "start_to_pre_contact",
                "controller": "online_computed_torque",
                "phase": "contact",
            },
        )
        sequences["action"] = action_sequence

        next_frame_number = 1

        def write_step(step_index: int) -> None:
            nonlocal next_frame_number
            local_step = step_index - press_start_step
            if local_step < 0:
                raise RuntimeError(
                    "press recorder received a step before recording origin"
                )
            timestamp_ns = local_step * TICK_NS
            for robot_id, channel_id in state_channels.items():
                payload = robot_state_payload(
                    env.model,
                    env.data,
                    robot_id,
                    local_step,
                    timestamp_ns,
                    sequences[f"state_{robot_id}"],
                )
                if robot_id == "ur10e":
                    payload["tcp_pose_base_xyzw"] = env._tcp_pose_base().tolist()
                writer.add_message(
                    channel_id,
                    timestamp_ns,
                    json_bytes(payload),
                    timestamp_ns,
                    sequence=sequences[f"state_{robot_id}"],
                )
                sequences[f"state_{robot_id}"] += 1

            for robot_id, channel_id in control_channels.items():
                writer.add_message(
                    channel_id,
                    timestamp_ns,
                    json_bytes(
                        {
                            "schema_version": "ursim.computed_torque_step.v1",
                            "robot_id": robot_id,
                            "step_index": local_step,
                            "sim_time_ns": timestamp_ns,
                            "control": env._last_control_trace[robot_id],
                        }
                    ),
                    timestamp_ns,
                    sequence=sequences[f"control_{robot_id}"],
                )
                sequences[f"control_{robot_id}"] += 1

            switch_angle = float(
                env.model.get_joint("light_switch_JNT_socket_switch").get_dof_pos(
                    env.data
                )[0]
            )
            sequences["task"] = _write_event(
                writer,
                task_channel,
                sequences["task"],
                "physics_step",
                local_step,
                {
                    "episode_id": episode_id,
                    "task_phase": env._phase,
                    "readiness": env._task_status().get("readiness"),
                    "switch_angle_rad": switch_angle,
                    "environment_success": env._task_status()["environment_success"],
                    "first_switch_contact_pair": env._first_switch_contact_pair,
                    "contact_pairs": _all_contact_pairs(env),
                    "tcp_pose_base_xyzw": env._tcp_pose_base().tolist(),
                },
            )

            capture_step = round(next_frame_number / CAMERA_RATE_HZ / TIMESTEP_S)
            if local_step == capture_step:
                write_image("overview", local_step)
                write_image("wrist", local_step)
                next_frame_number += 1

        # Initial synchronized press-start state and images are at step zero.
        for robot_id, channel_id in state_channels.items():
            payload = robot_state_payload(
                env.model, env.data, robot_id, 0, 0, sequences[f"state_{robot_id}"]
            )
            if robot_id == "ur10e":
                payload["tcp_pose_base_xyzw"] = press_start_tcp
            writer.add_message(
                channel_id,
                0,
                json_bytes(payload),
                0,
                sequence=sequences[f"state_{robot_id}"],
            )
            sequences[f"state_{robot_id}"] += 1
        for role in ("overview", "wrist"):
            frame = pre_observation["frames"][role]
            meta_channel, image_channel = camera_channels[role]
            writer.add_message(
                meta_channel,
                0,
                json_bytes(
                    {
                        "schema_version": "ursim.image_frame.v1",
                        "entity_id": (
                            "ur3e_gemini336_sim_camera"
                            if role == "overview"
                            else "ur10e_gemini336_sim_camera"
                        ),
                        "frame_sequence": 0,
                        "sim_time_ns": 0,
                        "step_index": 0,
                        "width": frame["width"],
                        "height": frame["height"],
                        "pixel_format": "rgb8",
                        "T_base_camera": np.asarray(frame["T_base_camera"]).tolist(),
                        "calibration_id": frame["calibration_id"],
                    }
                ),
                0,
                sequence=0,
            )
            writer.add_message(
                image_channel,
                0,
                encode_compressed_image_cdr(
                    encode_rgb_png(np.asarray(frame["rgb"], dtype=np.uint8)),
                    0,
                    "C",
                ),
                0,
                sequence=0,
            )
            sequences[f"image_{role}"] = 1

        writer.add_message(
            action_channel,
            0,
            json_bytes(
                {
                    "schema_version": "ursim.light_switch_press_event.v1",
                    "event_type": "pre_contact_state",
                    "step_index": 0,
                    "sim_time_ns": 0,
                    "data": {
                        "measured_tcp_pose_base_xyzw": press_start_tcp,
                        "target_press_pose_base_xyzw": press_pose.tolist(),
                        "switch_angle_rad": switch_start_angle,
                    },
                }
            ),
            0,
            sequence=sequences["action"],
        )
        sequences["action"] += 1

        planned_waypoints: dict[int, dict[str, Any]] = {}
        next_physics_step = press_start_step + 1

        def on_waypoint(
            step_index: int, joint_target: list[float], joint_velocity: list[float]
        ) -> None:
            nonlocal sequences
            waypoint = {
                "step_index": step_index,
                "joint_position_target_rad": list(joint_target),
                "joint_velocity_target_rad_s": list(joint_velocity),
            }
            if step_index <= press_start_step:
                sequences["action"] = _write_event(
                    writer,
                    action_channel,
                    sequences["action"],
                    "planned_joint_reference",
                    0,
                    {
                        "planned_global_step_index": step_index,
                        "joint_position_target_rad": waypoint[
                            "joint_position_target_rad"
                        ],
                        "joint_velocity_target_rad_s": waypoint[
                            "joint_velocity_target_rad_s"
                        ],
                    },
                )
            else:
                planned_waypoints[step_index] = waypoint

        def on_step(step_index: int) -> None:
            nonlocal next_physics_step
            while next_physics_step <= step_index:
                ref = planned_waypoints.get(next_physics_step)
                if ref is not None:
                    sequences["action"] = _write_event(
                        writer,
                        action_channel,
                        sequences["action"],
                        "planned_joint_reference",
                        ref["step_index"] - press_start_step,
                        {
                            "planned_global_step_index": ref["step_index"],
                            "joint_position_target_rad": ref[
                                "joint_position_target_rad"
                            ],
                            "joint_velocity_target_rad_s": ref[
                                "joint_velocity_target_rad_s"
                            ],
                        },
                    )
                next_physics_step += 1
            write_step(step_index)

        env._capture_control_trace = True
        press_result = env._move_to_with_recording(
            target_pose=press_pose.tolist(),
            expected_episode_id=episode_id,
            on_waypoint=on_waypoint,
            on_step=on_step,
        )
        env._capture_control_trace = False
        final_step = round(env._sim_time_s / TIMESTEP_S) - press_start_step
        final_angle = float(
            env.model.get_joint("light_switch_JNT_socket_switch").get_dof_pos(env.data)[
                0
            ]
        )
        sequences["action"] = _write_event(
            writer,
            action_channel,
            sequences["action"],
            "press_result",
            final_step,
            {
                "result": press_result,
                "final_tcp_pose_base_xyzw": env._tcp_pose_base().tolist(),
                "switch_angle_rad": final_angle,
                "first_switch_contact_pair": env._first_switch_contact_pair,
                "environment_success": env._task_status()["environment_success"],
                "retract_executed": False,
            },
        )
        writer.add_metadata(
            name="ursim.diagnostic_config.v1",
            data={
                "task": "turn_light_switch",
                "diagnostic": "press_attempt",
                "seed": str(seed),
                "timestep_s": str(TIMESTEP_S),
                "camera_rate_hz": str(CAMERA_RATE_HZ),
                "pose_randomization_enabled": "false",
                "press_offset_m": str(PRESS_OFFSET_M),
            },
        )
        writer.finish()
        summary = {
            "schema": "ursim.light_switch_press_mcap_summary.v1",
            "seed": seed,
            "pose_randomization_enabled": False,
            "controller": "online_computed_torque",
            "unrecorded_setup": "normal Env move_to from reset pose to T_pre",
            "pre_contact_result": pre_result,
            "press_result": press_result,
            "press_start_tcp_pose_base_xyzw": press_start_tcp,
            "target_press_pose_base_xyzw": press_pose.tolist(),
            "final_tcp_pose_base_xyzw": env._tcp_pose_base().tolist(),
            "final_position_error_m": float(
                np.linalg.norm(env._tcp_pose_base()[:3] - press_pose[:3])
            ),
            "switch_angle_start_rad": switch_start_angle,
            "switch_angle_final_rad": final_angle,
            "first_switch_contact_pair": env._first_switch_contact_pair,
            "retract_executed": False,
            "mcap_path": str(mcap_path),
            "mcap_step_count": final_step,
            "overview_image_count": sequences["image_overview"],
            "wrist_image_count": sequences["image_wrist"],
            "planned_waypoint_count": len(planned_waypoints),
        }
        summary_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        return summary
    finally:
        env._capture_control_trace = False
        if writer is not None:
            writer.abort()
        env.close()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=ROOT
        / "outputs"
        / "ur_light_switch"
        / date.today().isoformat()
        / "press-diagnostic",
    )
    args = parser.parse_args()
    if args.seed < 0:
        parser.error("--seed must be nonnegative")
    summary = _record_press(args.output_dir, args.seed)
    print(
        json.dumps(
            {
                "press_status": summary["press_result"].get("status"),
                "final_position_error_m": summary["final_position_error_m"],
                "switch_angle_final_rad": summary["switch_angle_final_rad"],
                "mcap_path": summary["mcap_path"],
            },
            indent=2,
        ),
        flush=True,
    )
    return 0 if summary["press_result"].get("success") else 1


if __name__ == "__main__":
    raise SystemExit(main())
