"""Offline checks for isolated, versioned UR light-switch simulation state."""

import uuid

import numpy as np
import pytest

from tasks.turn_light_switch.env_server import (
    PrivateURSwitchEnv,
    pose_matrix,
    pose_xyzw,
    read_joint_state,
)


def _alignment_payload(env: PrivateURSwitchEnv, step: int) -> dict[str, object]:
    current = env._env
    positions = {
        "ur10e": list(read_joint_state(current.model, current.data, "ur10e")[0]),
        "ur3e": list(read_joint_state(current.model, current.data, "ur3e")[0]),
    }
    cameras = {
        role: current._capture_frame(role, camera)
        for role, camera in current._cameras.items()
    }
    switch_world = pose_matrix(
        np.asarray(
            current.model.get_link_poses(current.data)[
                current._links["light_switch_B_socket_switch"]
            ]
        )
    )
    switch_base = pose_xyzw(np.linalg.inv(current._base_pose_world()) @ switch_world)
    return {
        "instance_id": env.instance_id,
        "step": step,
        "joint_positions": positions,
        "tcp_offsets": {"ur10e": [0.0] * 6, "ur3e": [0.0] * 6},
        "cameras": {
            role: {
                "width": frame["width"],
                "height": frame["height"],
                "intrinsics": frame["intrinsics"],
                "T_base_camera": frame["T_base_camera"],
                "calibration_id": frame["calibration_id"],
            }
            for role, frame in cameras.items()
        },
        "switch_pose_base": switch_base,
        "rocker_angle_rad": current._switch_angle_rad(),
    }


def test_private_versions_isolate_candidate_rollout() -> None:
    first = PrivateURSwitchEnv(uuid.uuid4().hex)
    second = PrivateURSwitchEnv(uuid.uuid4().hex)
    try:
        payload = _alignment_payload(first, 4)
        geometry = first.inspect(instance_id=first.instance_id)["geometry"]
        assert geometry["initial_switch_off_angle_rad"] == pytest.approx(0.066323)
        assert len(geometry["housing_points_local_m"]) >= 64
        assert all(
            len(surface["points_local_m"]) >= 64
            for surface in geometry["rocker_surfaces"]
        )
        published = first.apply_alignment(**payload)
        version = published["version"]
        payload["step"] = -1
        with pytest.raises(ValueError, match="nonnegative"):
            first.apply_alignment(**payload)
        before = first.inspect(instance_id=first.instance_id, version=version)
        rocker_geometry = before["rocker_contact_geometry"]
        assert rocker_geometry is not None
        point_base, normal_base = first._env._compute_rocker_plane_base()
        assert np.allclose(rocker_geometry["point_base_m"], point_base)
        assert np.allclose(rocker_geometry["outward_normal_base"], normal_base)
        assert "rocker_contact_geometry" not in first.inspect(
            instance_id=first.instance_id, version=version, entities=["switch"]
        )
        overview = first.render(
            instance_id=first.instance_id, version=version, view="overview"
        )["frame"]
        custom_camera = dict(payload["cameras"]["wrist"])
        custom_camera["width"] = 96
        custom_camera["height"] = 64
        custom_camera["intrinsics"] = np.asarray(
            [[80.0, 0.0, 43.5], [0.0, 70.0, 27.25], [0.0, 0.0, 1.0]]
        )
        custom = first.render(
            instance_id=first.instance_id, version=version, view=custom_camera
        )["frame"]
        assert overview["rgb"].shape == (overview["height"], overview["width"], 3)
        assert custom["rgb"].shape == (64, 96, 3)
        assert np.any(custom["rgb"])
        switch_point = np.asarray([*before["switch_pose_base"][:3], 1.0])
        camera_point = np.linalg.inv(custom_camera["T_base_camera"]) @ switch_point
        projected_col = round(
            custom_camera["intrinsics"][0, 0] * camera_point[0] / camera_point[2]
            + custom_camera["intrinsics"][0, 2]
        )
        projected_row = round(
            custom_camera["intrinsics"][1, 1] * camera_point[1] / camera_point[2]
            + custom_camera["intrinsics"][1, 2]
        )
        assert 0 <= projected_row < custom["height"]
        assert 0 <= projected_col < custom["width"]
        pixel_patch = custom["rgb"][
            max(0, projected_row - 3) : projected_row + 4,
            max(0, projected_col - 3) : projected_col + 4,
        ]
        assert np.any(pixel_patch)

        tcp_pose = first._env._tcp_pose_base().tolist()
        rollout = first.rollout(
            instance_id=first.instance_id,
            version=version,
            targets=[tcp_pose],
        )
        after = first.inspect(instance_id=first.instance_id, version=version)

        assert rollout["version"] == version
        assert rollout["candidate_id"]
        assert rollout["clearance_scope"] == "gripper_pad_to_switch_aabb_lower_bound"
        assert isinstance(rollout["min_clearance_m"], float)
        assert before["switch_pose_base"] == after["switch_pose_base"]
        assert before["rocker_angle_rad"] == after["rocker_angle_rad"]
        assert (
            second.inspect(instance_id=second.instance_id)["instance_id"]
            != first.instance_id
        )
        with pytest.raises(ValueError, match="stale or belongs"):
            second.inspect(instance_id=second.instance_id, version=version)
        unknown_payload = _alignment_payload(second, 5)
        unknown_payload["rocker_angle_rad"] = None
        unknown_version = second.apply_alignment(**unknown_payload)["version"]
        unknown = second.inspect(
            instance_id=second.instance_id,
            version=unknown_version,
            entities=["rocker"],
        )
        assert unknown["rocker_contact_geometry"] is None
    finally:
        first.shutdown()
        second.shutdown()


def test_private_preview_renders_candidates_without_publishing(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    env = PrivateURSwitchEnv(uuid.uuid4().hex)
    try:
        payload = _alignment_payload(env, 4)
        for camera, dimensions in zip(
            payload["cameras"].values(), ((128, 96), (96, 64)), strict=True
        ):
            camera["width"], camera["height"] = dimensions
            camera["intrinsics"] = np.asarray(
                [
                    [100.0, 0.0, (dimensions[0] - 1) / 2],
                    [0.0, 100.0, (dimensions[1] - 1) / 2],
                    [0.0, 0.0, 1.0],
                ]
            )
        aligned = env.apply_alignment(**payload)
        version = aligned["version"]
        before = env.inspect(instance_id=env.instance_id, version=version)
        published_scene = env._env
        published_frame = env.render(
            instance_id=env.instance_id, version=version, view="overview"
        )["frame"]
        published_model = env._env.model

        def reject_scene_rebuild(*args: object, **kwargs: object) -> None:
            raise AssertionError("private preview or publication rebuilt the scene")

        monkeypatch.setattr(
            "tasks.turn_light_switch.env_server.URSwitchEnv", reject_scene_rebuild
        )

        nominal = env.private_dispatch(
            "private.preview",
            {
                "instance_id": env.instance_id,
                "joint_positions": payload["joint_positions"],
                "cameras": payload["cameras"],
                "view": "overview",
            },
        )
        candidate_pose = list(payload["switch_pose_base"])
        candidate_pose[0] += 0.03
        candidate = env.preview(
            instance_id=env.instance_id,
            joint_positions=payload["joint_positions"],
            cameras=payload["cameras"],
            view="wrist",
            switch_pose_base=candidate_pose,
            rocker_angle_rad=-0.05,
        )
        shifted_camera = {
            **payload["cameras"]["overview"],
            "T_base_camera": payload["cameras"]["overview"]["T_base_camera"].copy(),
        }
        shifted_camera["T_base_camera"][0, 3] += 0.03
        shifted_cameras = {
            **payload["cameras"],
            "overview": shifted_camera,
        }
        shifted_preview = env.preview(
            instance_id=env.instance_id,
            joint_positions=payload["joint_positions"],
            cameras=shifted_cameras,
            view="overview",
        )

        assert nominal["instance_id"] == env.instance_id
        assert set(nominal) == {"instance_id", "frame"}
        assert nominal["frame"]["rgb"].shape == (96, 128, 3)
        assert candidate["frame"]["rgb"].shape == (64, 96, 3)
        assert np.any(nominal["frame"]["rgb"])
        assert np.any(candidate["frame"]["rgb"])
        assert (
            np.mean(
                np.abs(
                    shifted_preview["frame"]["rgb"].astype(np.int16)
                    - nominal["frame"]["rgb"].astype(np.int16)
                )
            )
            > 0.1
        )
        after = env.inspect(instance_id=env.instance_id, version=version)
        assert env._version == version
        assert env._env is published_scene
        assert env._env.model is published_model
        assert after == before
        published_after = env.render(
            instance_id=env.instance_id, version=version, view="overview"
        )["frame"]
        assert published_after["rgb"].shape == published_frame["rgb"].shape

        nominal_after_publish = env.preview(
            instance_id=env.instance_id,
            joint_positions=payload["joint_positions"],
            cameras=payload["cameras"],
            view="overview",
        )
        assert (
            np.mean(
                np.abs(
                    nominal_after_publish["frame"]["rgb"].astype(np.int16)
                    - nominal["frame"]["rgb"].astype(np.int16)
                )
            )
            < 1.0
        )

        next_payload = _alignment_payload(env, 5)
        next_payload["switch_pose_base"][0] += 0.01
        next_version = env.apply_alignment(**next_payload)["version"]
        assert next_version != version
        assert env._env is published_scene
        assert env._env.model is published_model
    finally:
        env.shutdown()
