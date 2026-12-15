"""Validate the model-run recording event boundary."""

from pathlib import Path

import numpy as np
import pytest

from tasks.turn_light_switch.env_server import (
    ORIENTATION_TOLERANCE_RAD,
    POSE_TOLERANCE_M,
    URSwitchEnv,
    _ModelRecording,
    _pose_errors,
)


def _event(kind: str, data: dict[str, object]) -> dict[str, object]:
    return {"kind": kind, "timestamp_ns": 1, "data": data}


def test_tool_request_allows_named_tools_without_args() -> None:
    event = URSwitchEnv._validate_record_event(
        _event("tool_request", {"tool_name": "view_env_state"})
    )

    assert event["data"] == {"tool_name": "view_env_state"}


def test_move_to_tool_request_accepts_named_pose_mapping() -> None:
    event = URSwitchEnv._validate_record_event(
        _event(
            "tool_request",
            {
                "tool_name": "move_to",
                "args": {
                    "x": 0.1,
                    "y": 0.2,
                    "z": 0.3,
                    "qx": 0.0,
                    "qy": 0.0,
                    "qz": 0.0,
                    "qw": 1.0,
                },
            },
        )
    )

    assert event["data"]["args"] == {
        "x": 0.1,
        "y": 0.2,
        "z": 0.3,
        "qx": 0.0,
        "qy": 0.0,
        "qz": 0.0,
        "qw": 1.0,
    }


def test_non_move_tool_args_and_pose_lists_are_rejected() -> None:
    with pytest.raises(ValueError, match="only move_to"):
        URSwitchEnv._validate_record_event(
            _event("tool_request", {"tool_name": "view_env_state", "args": {}})
        )
    with pytest.raises(ValueError, match="map x,y,z,qx,qy,qz,qw"):
        URSwitchEnv._validate_record_event(
            _event("tool_request", {"tool_name": "move_to", "args": [0.0] * 7})
        )


def test_public_not_reached_result_includes_pose_and_error_without_diagnostics() -> (
    None
):
    env = object.__new__(URSwitchEnv)
    result = env._public_move_result(
        {
            "success": False,
            "status": "not_reached",
            "motion_started": True,
            "tcp_pose": [0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 1.0],
            "position_error_m": 0.012,
            "orientation_error_rad": 0.04,
            "error": "privileged diagnostic detail",
            "reason_code": "collision_detected",
            "task_status": {"environment_success": False},
        }
    )

    assert result == {
        "success": False,
        "status": "not_reached",
        "motion_started": True,
        "tcp_pose": [0.1, 0.2, 0.3, 0.0, 0.0, 0.0, 1.0],
        "position_error_m": 0.012,
        "orientation_error_rad": 0.04,
    }


@pytest.mark.parametrize(
    (
        "position_error",
        "orientation_error",
        "position_exceeded",
        "orientation_exceeded",
    ),
    [
        (0.0021, 0.0, True, False),
        (0.0, 0.0301, False, True),
        (0.0021, 0.0301, True, True),
        (POSE_TOLERANCE_M - 1e-6, ORIENTATION_TOLERANCE_RAD - 1e-6, False, False),
    ],
)
def test_pose_errors_cover_independent_and_combined_tolerance_failures(
    position_error: float,
    orientation_error: float,
    position_exceeded: bool,
    orientation_exceeded: bool,
) -> None:
    target = np.asarray([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
    measured = np.asarray(
        [
            position_error,
            0.0,
            0.0,
            0.0,
            0.0,
            np.sin(orientation_error / 2),
            np.cos(orientation_error / 2),
        ]
    )

    actual_position, actual_orientation = _pose_errors(target, measured)

    assert (actual_position > POSE_TOLERANCE_M) is position_exceeded
    assert (actual_orientation > ORIENTATION_TOLERANCE_RAD) is orientation_exceeded


def test_terminal_event_is_deduplicated(tmp_path: Path) -> None:
    recording = _ModelRecording(tmp_path / "model-test.mcap", hz=5.0)
    terminal = _event(
        "env_terminal_state",
        {"environment_success": None, "phase": "uninitialized"},
    )

    first_index = recording.write_event(terminal)
    duplicate_index = recording.write_event(terminal | {"timestamp_ns": 2})
    result = recording.finish()

    assert first_index == duplicate_index == 1
    assert result["event_count"] == 1


def test_recording_metadata_retains_final_switch_angle(tmp_path: Path) -> None:
    recording = _ModelRecording(tmp_path / "model-angle.mcap", hz=5.0)
    terminal_state = {
        "episode_id": "episode-1",
        "environment_success": None,
        "phase": "approach",
        "switch_angle_rad": 0.42,
    }

    recording.set_authoritative_terminal_state(terminal_state)
    result = recording.finish()

    assert result["authoritative_terminal_state"] == terminal_state
