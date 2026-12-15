"""Record the T_pre-to-contact move with socket collisions disabled in memory."""

import argparse
import json
import math
from datetime import date
from pathlib import Path
from typing import Any

import motrixsim as mx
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
    JOINT_NAMES,
    TCP_LINK,
    TIMESTEP_S,
    URSwitchEnv,
    pose_matrix,
    pose_xyzw,
)
from tasks.turn_light_switch.scene_manifest import (
    entity_list,
    load_effective_scene,
    mapping,
)

ROOT = Path(__file__).resolve().parents[2]
TICK_NS = round(TIMESTEP_S * 1_000_000_000)
CAMERA_RATE_HZ = 10
EVENT_SCHEMA = b"""{
  "type": "object",
  "required": ["schema_version", "event_type", "step_index", "sim_time_ns", "data"],
  "properties": {
    "schema_version": {"const": "ursim.light_switch_diagnostic_event.v1"},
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


def _write_event(
    writer: Any,
    channel_id: int,
    sequence: int,
    event_type: str,
    step_index: int,
    data: dict[str, Any],
) -> int:
    timestamp_ns = step_index * TICK_NS
    payload = {
        "schema_version": "ursim.light_switch_diagnostic_event.v1",
        "event_type": event_type,
        "step_index": step_index,
        "sim_time_ns": timestamp_ns,
        "data": data,
    }
    writer.add_message(
        channel_id,
        timestamp_ns,
        json_bytes(payload),
        timestamp_ns,
        sequence=sequence,
    )
    return sequence + 1


def _robot_collision_candidates(
    model: mx.SceneModel,
) -> tuple[np.ndarray, dict[tuple[int, int], dict[str, str]]]:
    collidable: list[tuple[int, str, str, str | None]] = []
    for index, geom in enumerate(model.geoms):
        if (
            geom.visual_only
            or geom.collision_group == 0
            or geom.collision_affinity == 0
        ):
            continue
        link_name = geom.link.name if geom.link is not None else "unknown_link"
        robot_id = next(
            (robot for robot in ("ur10e", "ur3e") if link_name.startswith(f"{robot}_")),
            None,
        )
        if robot_id is None:
            continue
        raw_name = model.geom_names[index]
        geom_name = raw_name if isinstance(raw_name, str) else f"geom:{index}"
        collidable.append((index, geom_name, link_name, robot_id))

    scene_geoms: list[tuple[int, str, str, str | None]] = []
    for index, geom in enumerate(model.geoms):
        if (
            geom.visual_only
            or geom.collision_group == 0
            or geom.collision_affinity == 0
        ):
            continue
        link_name = geom.link.name if geom.link is not None else "unknown_link"
        raw_name = model.geom_names[index]
        geom_name = raw_name if isinstance(raw_name, str) else f"geom:{index}"
        robot_id = next(
            (robot for robot in ("ur10e", "ur3e") if link_name.startswith(f"{robot}_")),
            None,
        )
        scene_geoms.append((index, geom_name, link_name, robot_id))

    labels: dict[tuple[int, int], dict[str, str]] = {}
    pairs: list[tuple[int, int]] = []
    robot_indices = {geom[0] for geom in collidable}
    for left in scene_geoms:
        for right in scene_geoms:
            if left[0] >= right[0] or (
                left[0] not in robot_indices and right[0] not in robot_indices
            ):
                continue
            key = (left[0], right[0])
            pairs.append(key)
            if left[3] is not None and right[3] is not None:
                category = "robot_self" if left[3] == right[3] else "robot_robot"
            else:
                category = "robot_environment"
            labels[key] = {
                "geom_a": left[1],
                "link_a": left[2],
                "geom_b": right[1],
                "link_b": right[2],
                "category": category,
            }
    return np.asarray(pairs, dtype=np.uint32), labels


def _active_robot_collisions(
    env: URSwitchEnv,
    candidate_pairs: np.ndarray,
    labels: dict[tuple[int, int], dict[str, str]],
) -> dict[str, dict[str, str]]:
    query = env.model.get_contact_query(env.data)
    if query.num_contacts == 0 or candidate_pairs.size == 0:
        return {}
    active = query.is_colliding(candidate_pairs)
    return {
        f"{left}:{right}": labels[(left, right)]
        for (left, right), is_active in zip(
            candidate_pairs.tolist(), active.tolist(), strict=True
        )
        if is_active
    }


def _tcp_pose_for_joint_target(
    env: URSwitchEnv, joint_target: list[float]
) -> list[float]:
    reference_data = env._clone_data()
    for joint_name, position in zip(JOINT_NAMES, joint_target, strict=True):
        joint = env.model.get_joint(f"ur10e_{joint_name}")
        if joint is None:
            raise RuntimeError(f"Missing UR10e joint for TCP reference: {joint_name}")
        joint.set_dof_pos(reference_data, [position])
    mx.forward_kinematic(env.model, reference_data)
    link_index = env._links[TCP_LINK]
    reference_tcp_world = pose_matrix(
        env.model.get_link_poses(reference_data)[link_index]
    )
    reference_tcp_base = np.linalg.inv(env._base_pose_world()) @ reference_tcp_world
    return pose_xyzw(reference_tcp_base).tolist()


def _robot_link_contact_wrenches(env: URSwitchEnv) -> dict[str, dict[str, float]]:
    wrenches = env.model.get_link_net_contact_forces(env.data)
    result: dict[str, dict[str, float]] = {}
    for link_name, wrench in zip(env.model.link_names, wrenches, strict=True):
        if not link_name.startswith(("ur10e_", "ur3e_")):
            continue
        force_norm = float(np.linalg.norm(np.asarray(wrench[:3], dtype=np.float64)))
        moment_norm = float(np.linalg.norm(np.asarray(wrench[3:], dtype=np.float64)))
        if force_norm > 1e-6 or moment_norm > 1e-8:
            result[link_name] = {
                "force_norm_n": force_norm,
                "moment_norm_nm": moment_norm,
            }
    return result


def _record(
    output_dir: Path, seed: int, switch_collisions_enabled: bool
) -> dict[str, Any]:
    _, task_scene, _ = load_effective_scene()
    switch = entity_list(task_scene, "task scene")[0]
    randomization = mapping(switch["pose_randomization"], "pose_randomization")
    if randomization["enabled"]:
        raise ValueError("recording requires switch pose randomization to be disabled")

    output_dir.mkdir(parents=True, exist_ok=True)
    mcap_path = output_dir / "precontact-to-contact.mcap"
    summary_path = output_dir / "precontact-to-contact-summary.json"
    env = URSwitchEnv(
        headless=True,
        disable_switch_collisions=not switch_collisions_enabled,
    )
    writer: Any | None = None
    summary: dict[str, Any] = {
        "schema": "ursim.light_switch_precontact_to_contact.v1",
        "seed": seed,
        "pose_randomization_enabled": False,
        "switch_collisions_enabled": switch_collisions_enabled,
        "switch_collisions_disabled": not switch_collisions_enabled,
        "controller": "online_computed_torque",
        "contact_point_frame": "ur10e_flange",
        "contact_point_tcp_m": env._gripper_contact_point_tcp.tolist(),
        "timestep_s": TIMESTEP_S,
        "camera_rate_hz": CAMERA_RATE_HZ,
    }
    try:
        _, info = env.reset(seed=seed, gripper_command=1.0)
        episode_id = str(info["task_status"]["episode_id"])
        switch_collision_geoms = [
            geom.name
            for geom in env.model.geoms
            if isinstance(geom.name, str) and geom.name.startswith("light_switch_C_")
        ]
        if not switch_collision_geoms:
            raise RuntimeError("No switch collision geoms were loaded")
        if switch_collisions_enabled:
            if any(
                geom.collision_group == 0 or geom.collision_affinity == 0
                for geom in env.model.geoms
                if isinstance(geom.name, str)
                and geom.name.startswith("light_switch_C_")
            ):
                raise RuntimeError("Switch collision geoms are not enabled")
        elif any(
            geom.collision_group != 0 or geom.collision_affinity != 0
            for geom in env.model.geoms
            if isinstance(geom.name, str) and geom.name.startswith("light_switch_C_")
        ):
            raise RuntimeError("Not all switch collision geoms were disabled")

        start_pose = env._tcp_pose_base().copy()
        surface_point, surface_normal = env._fixed_surface_plane
        rotation = quaternion_xyzw_to_matrix(start_pose[3:])
        pre_contact_point = surface_point + surface_normal * APPROACH_OFFSET_M
        pre_contact_pose = np.r_[
            pre_contact_point - rotation @ env._gripper_contact_point_tcp,
            start_pose[3:],
        ]
        setup_result = env.move_to(
            target_pose=pre_contact_pose.tolist(),
            expected_episode_id=episode_id,
        )
        if not setup_result.get("success"):
            raise RuntimeError(f"Could not reach pre-contact pose: {setup_result}")
        _, pre_info = env.observe()
        if pre_info["task_status"]["phase"] != "approach":
            raise RuntimeError("Setup did not finish in the approach phase")

        press_surface_pose = np.r_[
            surface_point - rotation @ env._gripper_contact_point_tcp,
            start_pose[3:],
        ]
        contact_reference_target_base = (
            press_surface_pose[:3] + rotation @ env._gripper_contact_point_tcp
        )
        start_global_step = round(env._sim_time_s / TIMESTEP_S)
        pre_contact_tcp = env._tcp_pose_base().copy()
        switch_start_angle = float(
            env.model.get_joint("light_switch_JNT_socket_switch").get_dof_pos(env.data)[
                0
            ]
        )
        candidate_pairs, pair_labels = _robot_collision_candidates(env.model)
        writer = open_mcap_episode(mcap_path)

        action_channel = register_json_channel(
            writer,
            "/task/cartesian_action",
            "ursim.light_switch_diagnostic_event.v1",
            EVENT_SCHEMA,
        )
        collision_channel = register_json_channel(
            writer,
            "/robots/collision_state",
            "ursim.light_switch_diagnostic_event.v1",
            EVENT_SCHEMA,
        )
        collision_event_channel = register_json_channel(
            writer,
            "/robots/collision_events",
            "ursim.light_switch_diagnostic_event.v1",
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
        image_schema_id = writer.register_schema(
            name="sensor_msgs/msg/CompressedImage",
            encoding="ros2msg",
            data=COMPRESSED_IMAGE_SCHEMA,
        )
        camera_channels: dict[str, tuple[int, int, int, str]] = {}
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
                schema_id=image_schema_id,
            )
            camera_channels[role] = (
                info_channel,
                meta_channel,
                image_channel,
                entity_id,
            )

        sequences: dict[str, int] = {
            "action": 0,
            "collision_state": 0,
            "collision_event": 0,
        }
        sequences.update({f"state_{robot}": 0 for robot in state_channels})
        sequences.update({f"control_{robot}": 0 for robot in control_channels})
        sequences.update({"image_overview": 0, "image_wrist": 0})

        def write_image(role: str, local_step: int) -> None:
            timestamp_ns = local_step * TICK_NS
            frame = env._capture_frame(role, env._cameras[role])
            info_channel, meta_channel, image_channel, entity_id = camera_channels[role]
            frame_sequence = sequences[f"image_{role}"]
            if frame_sequence == 0:
                writer.add_message(
                    info_channel,
                    timestamp_ns,
                    json_bytes(
                        {
                            "schema_version": "ursim.camera_info.v1",
                            "entity_id": entity_id,
                            "role": role,
                            "resolution_px": [frame["width"], frame["height"]],
                            "intrinsics": np.asarray(frame["intrinsics"]).tolist(),
                            "T_base_camera": np.asarray(
                                frame["T_base_camera"]
                            ).tolist(),
                            "calibration_id": frame["calibration_id"],
                            "pixel_format": "rgb8",
                        }
                    ),
                    timestamp_ns,
                    sequence=0,
                )
            writer.add_message(
                meta_channel,
                timestamp_ns,
                json_bytes(
                    {
                        "schema_version": "ursim.image_frame.v1",
                        "entity_id": entity_id,
                        "frame_sequence": frame_sequence,
                        "sim_time_ns": timestamp_ns,
                        "step_index": local_step,
                        "width": frame["width"],
                        "height": frame["height"],
                        "pixel_format": "rgb8",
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

        previous_pairs: dict[str, dict[str, str]] = {}
        initial_pairs: dict[str, dict[str, str]] = {}
        collision_baseline_written = False
        waypoint_refs: dict[int, list[dict[str, object]]] = {}
        active_tcp_target_pose: list[float] | None = None
        last_reference_joint_target: tuple[float, ...] | None = None
        first_switch_collision: dict[str, object] | None = None
        next_waypoint_step = 0
        next_image_step = round(1 / CAMERA_RATE_HZ / TIMESTEP_S)
        collision_start_events = 0
        collision_end_events = 0
        maximum_simultaneous_pairs = 0
        query_steps = 0

        def write_state_and_contacts(global_step: int) -> None:
            nonlocal previous_pairs, next_image_step, query_steps
            nonlocal collision_start_events, collision_end_events
            nonlocal maximum_simultaneous_pairs
            nonlocal collision_baseline_written, initial_pairs
            nonlocal first_switch_collision, active_tcp_target_pose
            nonlocal last_reference_joint_target
            local_step = global_step - start_global_step
            timestamp_ns = local_step * TICK_NS
            control_trace = env._last_control_trace.get("ur10e")
            if control_trace is not None:
                raw_joint_target = control_trace["joint_position_target_rad"]
                reference_joint_target = tuple(
                    float(value) for value in raw_joint_target
                )
                if reference_joint_target != last_reference_joint_target:
                    active_tcp_target_pose = _tcp_pose_for_joint_target(
                        env, list(reference_joint_target)
                    )
                    last_reference_joint_target = reference_joint_target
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
                    measured_tcp = env._tcp_pose_base()
                    payload["tcp_pose_base_xyzw"] = measured_tcp.tolist()
                    if active_tcp_target_pose is not None:
                        target_tcp = np.asarray(
                            active_tcp_target_pose, dtype=np.float64
                        )
                        orientation_dot = min(
                            1.0,
                            abs(float(np.dot(measured_tcp[3:], target_tcp[3:]))),
                        )
                        payload["tcp_tracking"] = {
                            "reference_pose_base_xyzw": active_tcp_target_pose,
                            "position_error_m": float(
                                np.linalg.norm(measured_tcp[:3] - target_tcp[:3])
                            ),
                            "orientation_error_rad": 2.0 * math.acos(orientation_dot),
                        }
                writer.add_message(
                    channel_id,
                    timestamp_ns,
                    json_bytes(payload),
                    timestamp_ns,
                    sequence=sequences[f"state_{robot_id}"],
                )
                sequences[f"state_{robot_id}"] += 1
            for robot_id, channel_id in control_channels.items():
                if robot_id not in env._last_control_trace:
                    continue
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

            active_pairs = _active_robot_collisions(env, candidate_pairs, pair_labels)
            query_steps += 1
            maximum_simultaneous_pairs = max(
                maximum_simultaneous_pairs, len(active_pairs)
            )
            switch_pairs = {
                pair_key: pair
                for pair_key, pair in active_pairs.items()
                if pair["geom_a"].startswith("light_switch_C_")
                or pair["geom_b"].startswith("light_switch_C_")
            }
            if first_switch_collision is None and switch_pairs:
                first_switch_collision = {
                    "step_index": local_step,
                    "sim_time_ns": timestamp_ns,
                    "pairs": list(switch_pairs.values()),
                }
            if not collision_baseline_written:
                initial_pairs = active_pairs.copy()
                for pair_key in sorted(initial_pairs):
                    sequences["collision_event"] = _write_event(
                        writer,
                        collision_event_channel,
                        sequences["collision_event"],
                        "contact_present_at_start",
                        local_step,
                        initial_pairs[pair_key],
                    )
                collision_baseline_written = True
            else:
                for pair_key in sorted(set(active_pairs) - set(previous_pairs)):
                    collision_start_events += 1
                    sequences["collision_event"] = _write_event(
                        writer,
                        collision_event_channel,
                        sequences["collision_event"],
                        "contact_start",
                        local_step,
                        active_pairs[pair_key],
                    )
                for pair_key in sorted(set(previous_pairs) - set(active_pairs)):
                    collision_end_events += 1
                    sequences["collision_event"] = _write_event(
                        writer,
                        collision_event_channel,
                        sequences["collision_event"],
                        "contact_end",
                        local_step,
                        previous_pairs[pair_key],
                    )
            sequences["collision_state"] = _write_event(
                writer,
                collision_channel,
                sequences["collision_state"],
                "robot_collision_state",
                local_step,
                {
                    "active_pair_count": len(active_pairs),
                    "pairs": list(active_pairs.values()),
                    "switch_collision_pairs": list(switch_pairs.values()),
                    "simulator_contact_count": int(
                        env.model.get_contact_query(env.data).num_contacts
                    ),
                    "robot_link_net_contact_wrenches": (
                        _robot_link_contact_wrenches(env)
                        if switch_collisions_enabled
                        else {}
                    ),
                },
            )
            previous_pairs = active_pairs
            while next_image_step <= local_step:
                write_image("overview", local_step)
                write_image("wrist", local_step)
                next_image_step += round(1 / CAMERA_RATE_HZ / TIMESTEP_S)

        # Establish the MCAP origin at T_pre, with the initial RGB and collision state.
        sequences["action"] = _write_event(
            writer,
            action_channel,
            sequences["action"],
            "precontact_start",
            0,
            {
                "episode_id": episode_id,
                "seed": seed,
                "setup_move_from_reset": setup_result,
                "measured_tcp_pose_base_xyzw": pre_contact_tcp.tolist(),
                "requested_contact_pose_base_xyzw": press_surface_pose.tolist(),
                "switch_collisions_enabled": switch_collisions_enabled,
                "switch_collision_geometries": switch_collision_geoms,
                "press_travel_executed_m": 0.0,
            },
        )
        write_state_and_contacts(start_global_step)
        write_image("overview", 0)
        write_image("wrist", 0)
        next_image_step = round(1 / CAMERA_RATE_HZ / TIMESTEP_S)

        def on_waypoint(
            global_step: int,
            joint_target: list[float],
            joint_velocity: list[float],
        ) -> None:
            waypoint_refs.setdefault(global_step, []).append(
                {
                    "joint_position_target_rad": list(joint_target),
                    "joint_velocity_target_rad_s": list(joint_velocity),
                }
            )

        def on_step(global_step: int) -> None:
            nonlocal next_waypoint_step
            while next_waypoint_step <= global_step:
                for reference in waypoint_refs.pop(next_waypoint_step, []):
                    sequences["action"] = _write_event(
                        writer,
                        action_channel,
                        sequences["action"],
                        "planned_joint_reference",
                        next_waypoint_step - start_global_step,
                        reference,
                    )
                next_waypoint_step += 1
            write_state_and_contacts(global_step)

        env._capture_control_trace = True
        contact_result = env._move_to_with_recording(
            target_pose=press_surface_pose.tolist(),
            expected_episode_id=episode_id,
            on_waypoint=on_waypoint,
            on_step=on_step,
        )
        env._capture_control_trace = False
        final_global_step = round(env._sim_time_s / TIMESTEP_S)
        final_local_step = final_global_step - start_global_step
        final_tcp = env._tcp_pose_base().copy()
        switch_final_angle = float(
            env.model.get_joint("light_switch_JNT_socket_switch").get_dof_pos(env.data)[
                0
            ]
        )
        sequences["action"] = _write_event(
            writer,
            action_channel,
            sequences["action"],
            "contact_move_result",
            final_local_step,
            {
                "result": contact_result,
                "final_tcp_pose_base_xyzw": final_tcp.tolist(),
                "switch_angle_start_rad": switch_start_angle,
                "switch_angle_final_rad": switch_final_angle,
                "switch_state_unchanged": abs(switch_final_angle - switch_start_angle)
                <= 1e-7,
                "press_travel_executed_m": 0.0,
                "robot_collision_pairs_still_active": list(previous_pairs.values()),
            },
        )
        summary.update(
            {
                "episode_id": episode_id,
                "switch_collisions_enabled": switch_collisions_enabled,
                "switch_collision_geometries": switch_collision_geoms,
                "switch_collision_geom_count": len(switch_collision_geoms),
                "precontact_setup_result": setup_result,
                "precontact_tcp_pose_base_xyzw": pre_contact_tcp.tolist(),
                "contact_point_frame": "ur10e_flange",
                "contact_point_tcp_m": env._gripper_contact_point_tcp.tolist(),
                "precontact_reference_point_base_m": pre_contact_point.tolist(),
                "contact_reference_target_base_m": contact_reference_target_base.tolist(),
                "contact_target_pose_base_xyzw": press_surface_pose.tolist(),
                "contact_move_result": contact_result,
                "final_tcp_pose_base_xyzw": final_tcp.tolist(),
                "final_position_error_m": float(
                    np.linalg.norm(final_tcp[:3] - press_surface_pose[:3])
                ),
                "switch_angle_start_rad": switch_start_angle,
                "switch_angle_final_rad": switch_final_angle,
                "switch_state_unchanged": abs(switch_final_angle - switch_start_angle)
                <= 1e-7,
                "press_or_retract_executed": False,
                "robot_collision_candidate_pair_count": int(candidate_pairs.shape[0]),
                "robot_collision_query_steps": query_steps,
                "robot_collision_start_events": collision_start_events,
                "robot_collision_end_events": collision_end_events,
                "robot_collision_pairs_at_segment_start": list(initial_pairs.values()),
                "first_switch_collision": first_switch_collision,
                "maximum_simultaneous_robot_collision_pairs": maximum_simultaneous_pairs,
                "robot_collision_pairs_still_active_at_end": list(
                    previous_pairs.values()
                ),
                "mcap": mcap_path.name,
                "mcap_step_count": final_local_step,
                "robot_state_samples_per_robot": query_steps,
                "camera_frame_count_per_camera": sequences["image_overview"],
                "camera_rate_hz": CAMERA_RATE_HZ,
            }
        )
        writer.add_metadata(
            name="ursim.diagnostic_config.v1",
            data={
                "task": "turn_light_switch",
                "diagnostic": "precontact_to_contact",
                "seed": str(seed),
                "timestep_s": str(TIMESTEP_S),
                "camera_rate_hz": str(CAMERA_RATE_HZ),
                "switch_collisions_enabled": str(switch_collisions_enabled).lower(),
                "pose_randomization_enabled": "false",
            },
        )
        writer.finish()
        summary_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        return summary
    finally:
        env._capture_control_trace = False
        if writer is not None:
            writer.abort()
        env.close()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument(
        "--switch-collisions",
        choices=("enabled", "disabled"),
        default="enabled",
        help="enable the socket collision geoms or mask them out in memory",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=ROOT
        / "outputs"
        / "ur_light_switch"
        / date.today().isoformat()
        / "precontact-to-contact-switch-collision",
    )
    args = parser.parse_args()
    if args.seed < 0:
        parser.error("--seed must be nonnegative")
    print(
        json.dumps(
            _record(
                args.output_dir,
                args.seed,
                switch_collisions_enabled=args.switch_collisions == "enabled",
            ),
            indent=2,
        ),
        flush=True,
    )


if __name__ == "__main__":
    main()
