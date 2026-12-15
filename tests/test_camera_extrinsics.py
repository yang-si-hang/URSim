"""Protect the accepted UR camera hand-eye results and scene transforms."""

from check.verify_camera_extrinsics import verify_camera_extrinsics


def test_camera_extrinsics_match_locked_handeye_results() -> None:
    assert verify_camera_extrinsics() == [
        "ur3e_gemini336_sim_camera",
        "ur10e_gemini336_sim_camera",
    ]
