"""Checks dataset recording settings for the shared UR controller."""

from decimal import Decimal
from pathlib import Path

import motrixsim as mx
import pytest
from mcap.reader import make_reader

from scripts.control_ur10e import (
    GRIPPER_ACTUATOR,
    JOINT_ACTUATOR_SUFFIXES,
    ROBOT_IDS,
    TORQUE_CONTROL_TIMESTEP_S,
    apply_gravity_compensated_pd,
    build_gravity_compensation_chains,
    load_joint_effort_limits,
    load_joint_pd_gains,
    read_joint_state,
)
from scripts.record_dataset import (
    ROOT,
    open_mcap_episode,
    parse_config,
    record_episode,
    recording_config_snapshot,
)
from tasks.turn_light_switch.view_scene import build_scene


def test_turn_light_switch_recording_uses_validated_controller_timestep() -> None:
    parsed_config = parse_config(Path("tasks/turn_light_switch/recording.yaml"))

    assert parsed_config[2] == Decimal("0.002")


def test_recording_config_snapshot_resolves_motion_and_camera_configuration() -> None:
    config_path = Path("tasks/turn_light_switch/recording_cartesian_x_015.yaml")
    parsed = parse_config(config_path)
    snapshot = recording_config_snapshot(
        ROOT / config_path,
        parsed[0],
        parsed[1],
        parsed[2],
        parsed[3],
        parsed[4],
        parsed[5],
        parsed[6],
        parsed[9],
        parsed[10],
    )

    effective = snapshot["effective_config"]
    assert isinstance(effective, dict)
    assert effective["robots"] == ["ur10e"]
    assert len(effective["actions"]) > 1
    assert [camera["entity_id"] for camera in effective["cameras"]] == [
        "ur3e_gemini336_sim_camera",
        "ur10e_gemini336_sim_camera",
    ]
    assert all(source["sha256"] for source in snapshot["sources"])


def test_public_recording_api_rejects_missing_required_configuration(
    tmp_path: Path,
) -> None:
    invalid_config = tmp_path / "recording.yaml"
    invalid_config.write_text("schema: ursim.dataset_recording.v1\n", encoding="utf-8")

    with pytest.raises(ValueError, match="task must be a safe output directory name"):
        record_episode(invalid_config)


def test_shared_mcap_session_commits_only_after_success(tmp_path: Path) -> None:
    final_path = tmp_path / "episode.mcap"
    with open_mcap_episode(final_path) as episode:
        channel = episode.register_json_channel(
            "/test", "test.v1", b'{"type":"object"}'
        )
        episode.add_message(channel, 0, b"{}")
        episode.add_metadata(name="test", data={"status": "complete"})

    assert final_path.is_file()
    assert not (tmp_path / ".episode.mcap.partial").exists()
    with final_path.open("rb") as stream:
        assert len(list(make_reader(stream).iter_messages())) == 1


def test_shared_mcap_session_preserves_partial_on_abort(tmp_path: Path) -> None:
    final_path = tmp_path / "episode.mcap"
    episode = open_mcap_episode(final_path)
    episode.abort()

    assert not final_path.exists()
    assert (tmp_path / ".episode.mcap.partial").is_file()


def test_recording_rejects_unvalidated_robot_controller_timestep(
    tmp_path: Path,
) -> None:
    source = ROOT / "tasks/turn_light_switch/recording.yaml"
    invalid_config = tmp_path / "recording.yaml"
    invalid_config.write_text(
        source.read_text(encoding="utf-8").replace(
            "timestep_s: 0.002", "timestep_s: 0.005"
        ),
        encoding="utf-8",
    )

    with pytest.raises(ValueError, match="timestep_s must be 0.002 s"):
        parse_config(invalid_config)


def test_recording_accepts_ur3e_position_actions_without_gripper_command(
    tmp_path: Path,
) -> None:
    source = ROOT / "tasks/turn_light_switch/recording.yaml"
    ur3e_config = tmp_path / "recording.yaml"
    ur3e_config.write_text(
        source.read_text(encoding="utf-8")
        .replace("robot_id: ur10e", "robot_id: ur3e")
        .replace("    gripper_command: 0\n", ""),
        encoding="utf-8",
    )

    parsed_config = parse_config(ur3e_config)

    assert parsed_config[9][0].robot_id == "ur3e"
    assert parsed_config[9][0].gripper_command is None


def test_recording_rejects_legacy_offline_feedforward_field(
    tmp_path: Path,
) -> None:
    source = ROOT / "tasks/turn_light_switch/recording.yaml"
    invalid_config = tmp_path / "recording.yaml"
    source_text = source.read_text(encoding="utf-8").replace(
        "    gripper_command: 0",
        "    joint_feedforward_torque_nm: null\n    gripper_command: 0",
    )
    invalid_config.write_text(source_text, encoding="utf-8")

    with pytest.raises(
        ValueError, match="joint_feedforward_torque_nm is no longer supported"
    ):
        parse_config(invalid_config)


def test_recording_accepts_both_robots_at_one_action_step(tmp_path: Path) -> None:
    source = ROOT / "tasks/turn_light_switch/recording.yaml"
    dual_action_config = tmp_path / "recording.yaml"
    source_text = source.read_text(encoding="utf-8")
    ur3e_action = """  - robot_id: ur3e
    accept_at_sim_time_s: 0.0
    joint_target_rad: [0.0, -1.5707963267948966, 1.5707963267948966, -1.5707963267948966, -1.5707963267948966, 0.0]
"""
    dual_action_config.write_text(
        source_text.replace("\ncameras:\n", f"\n{ur3e_action}\ncameras:\n"),
        encoding="utf-8",
    )

    parsed_config = parse_config(dual_action_config)

    assert tuple(action.robot_id for action in parsed_config[9]) == (
        "ur10e",
        "ur3e",
    )


def test_task_scene_supports_the_shared_torque_controller() -> None:
    model, data = build_scene(actuation_mode="torque")
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    chains = build_gravity_compensation_chains(model)
    for robot_id in ROBOT_IDS:
        for suffix in JOINT_ACTUATOR_SUFFIXES:
            assert model.get_actuator_index(f"{robot_id}_{suffix}") is not None
    assert model.get_actuator_index(GRIPPER_ACTUATOR) is not None
    initial_positions = {
        robot_id: read_joint_state(model, data, robot_id)[0] for robot_id in ROBOT_IDS
    }
    controller_config = {
        robot_id: (
            *load_joint_pd_gains(robot_id),
            load_joint_effort_limits(robot_id),
        )
        for robot_id in ROBOT_IDS
    }

    for _ in range(10):
        for robot_id in ROBOT_IDS:
            proportional_gains, derivative_gains, limits = controller_config[robot_id]
            apply_gravity_compensated_pd(
                model,
                data,
                chains[robot_id],
                robot_id,
                initial_positions[robot_id],
                proportional_gains,
                derivative_gains,
                limits,
            )
        mx.step(model, data)
