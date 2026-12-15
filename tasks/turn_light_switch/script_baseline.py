"""Run the privileged fixed-pose light-switch baseline in MotrixSim.

The runner reads the simulated switch pose to construct one contact and one
pre-contact target. It writes step observations and results beneath outputs/.

Example: .venv/bin/python -m tasks.turn_light_switch.script_baseline
"""

import argparse
import json
from datetime import date
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image

from scripts.transforms import quaternion_xyzw_to_matrix
from tasks.turn_light_switch.env_server import (
    APPROACH_OFFSET_M,
    PRESS_OFFSET_M,
    SWITCH_LINK,
    URSwitchEnv,
)
from tasks.turn_light_switch.scene_manifest import (
    entity_list,
    load_effective_scene,
    mapping,
)

ROOT = Path(__file__).resolve().parents[2]


def _save_observation(
    output_dir: Path, name: str, observation: dict[str, Any]
) -> dict[str, Any]:
    frames: dict[str, Any] = {}
    for role, frame in observation["frames"].items():
        Image.fromarray(np.asarray(frame["rgb"], dtype=np.uint8)).save(
            output_dir / f"{name}_{role}.png"
        )
        frames[role] = {
            key: (
                np.asarray(value).tolist() if isinstance(value, np.ndarray) else value
            )
            for key, value in frame.items()
            if key != "rgb"
        }
    return frames


def run_script_baseline(
    output_path: Path, seed: int = 0, robot_state_snapshot: Path | None = None
) -> dict[str, Any]:
    """Execute start, pre-contact, press, retract and return in one sim episode."""
    _, task_scene, _ = load_effective_scene()
    switch = entity_list(task_scene, "task scene")[0]
    randomization = mapping(switch["pose_randomization"], "pose_randomization")
    if randomization["enabled"]:
        raise ValueError("script baseline requires switch randomization to be disabled")

    output_path.parent.mkdir(parents=True, exist_ok=True)
    artifact_dir = output_path.parent / output_path.stem
    env = URSwitchEnv(
        headless=True,
        robot_state_snapshot=robot_state_snapshot,
    )
    try:
        observation, info = env.reset(seed=seed, gripper_command=1.0)
        episode_id = info["task_status"]["episode_id"]
        start_pose = env._tcp_pose_base().copy()
        surface_point_base, surface_normal_base = env._fixed_surface_plane
        rotation = quaternion_xyzw_to_matrix(start_pose[3:])
        pre_contact_pad_center = (
            surface_point_base + surface_normal_base * APPROACH_OFFSET_M
        )
        closed_data = env._clone_data()
        switch_joint = env.model.get_joint("light_switch_JNT_socket_switch")
        switch_joint.set_dof_pos(
            closed_data, [float(switch["target_joint_position_rad"])]
        )
        env_module = __import__("tasks.turn_light_switch.env_server", fromlist=["mx"])
        env_module.mx.forward_kinematic(env.model, closed_data)
        rocker_pose_world = env_module.pose_matrix(
            env.model.get_link_poses(closed_data)[env._links[SWITCH_LINK]]
        )
        base_pose_world = env._base_pose_world()
        rocker_pose_base = np.linalg.inv(base_pose_world) @ rocker_pose_world
        closed_surface_point = (
            rocker_pose_base @ np.asarray([0.0, -0.00575, 0.020, 1.0])
        )[:3]
        closed_surface_normal = rocker_pose_base[:3, :3] @ np.asarray([0.0, -1.0, 0.0])
        axis_denominator = float(surface_normal_base @ closed_surface_normal)
        if abs(axis_denominator) < 1e-6:
            raise ValueError("press axis is parallel to the closed rocker surface")
        press_depth = (
            -float((closed_surface_point - surface_point_base) @ closed_surface_normal)
            / axis_denominator
        )
        press_pad_center = surface_point_base - surface_normal_base * press_depth
        pre_contact_pose = np.r_[
            pre_contact_pad_center - rotation @ env._gripper_contact_point_tcp,
            start_pose[3:],
        ]
        press_pose = np.r_[
            press_pad_center - rotation @ env._gripper_contact_point_tcp,
            start_pose[3:],
        ]
        root_body_name = f"light_switch_{switch['root_body']}"
        articulated_body_name = f"light_switch_{switch['articulated_body']}"
        switch_root_pose = np.asarray(
            env.model.get_link_poses(env.data)[env._links[root_body_name]],
            dtype=np.float64,
        )
        rocker_body_pose = np.asarray(
            env.model.get_link_poses(env.data)[env._links[SWITCH_LINK]],
            dtype=np.float64,
        )
        artifact_dir.mkdir(parents=True, exist_ok=True)
        report: dict[str, Any] = {
            "schema": "ursim.light_switch_script_baseline.v1",
            "seed": seed,
            "pose_randomization_enabled": False,
            "switch_root_body": root_body_name,
            "switch_root_pose_world": switch_root_pose.tolist(),
            "rocker_body": articulated_body_name,
            "rocker_body_pose_world": rocker_body_pose.tolist(),
            "episode_id": episode_id,
            "start_tcp_pose_base": start_pose.tolist(),
            "pre_contact_tcp_pose_base": pre_contact_pose.tolist(),
            "press_tcp_pose_base": press_pose.tolist(),
            "approach_offset_m": APPROACH_OFFSET_M,
            "press_offset_m": PRESS_OFFSET_M,
            "press_depth_to_closed_surface_m": press_depth,
            "closed_rocker_surface_point_base_m": closed_surface_point.tolist(),
            "closed_rocker_surface_normal_base": closed_surface_normal.tolist(),
            "surface_point_base_m": surface_point_base.tolist(),
            "surface_normal_base": surface_normal_base.tolist(),
            "observations": {},
            "actions": [],
        }
        report["observations"]["initial"] = _save_observation(
            artifact_dir, "initial", observation
        )

        action_targets = (
            ("pre_contact", pre_contact_pose),
            ("press", press_pose),
            ("retract", pre_contact_pose),
        )
        environment_success_after_retract: bool | None = None
        for name, target in action_targets:
            result = env.move_to(
                target_pose=target.tolist(),
                expected_episode_id=episode_id,
            )
            if name == "retract" and result.get("success"):
                env._settle_switch_state(closed_episode=False)
            observation, info = env.observe()
            switch_angle = float(
                env.model.get_joint("light_switch_JNT_socket_switch").get_dof_pos(
                    env.data
                )[0]
            )
            record = {
                "name": name,
                "target_tcp_pose_base": target.tolist(),
                "result": result,
                "measured_tcp_pose_base": env._tcp_pose_base().tolist(),
                "task_status": info["task_status"],
                "switch_angle_rad": switch_angle,
                "first_switch_contact_pair": env._first_switch_contact_pair,
            }
            report["actions"].append(record)
            report["observations"][name] = _save_observation(
                artifact_dir, name, observation
            )
            if not result.get("success"):
                break
            if name == "retract":
                environment_success_after_retract = info["task_status"][
                    "environment_success"
                ]

        report["environment_success_after_retract"] = environment_success_after_retract
        if environment_success_after_retract is True:
            return_result = env._return_to_start_for_baseline(
                target_pose=start_pose.tolist(),
                expected_episode_id=episode_id,
            )
            observation, info = env.observe()
            return_record = {
                "name": "return_to_start",
                "target_tcp_pose_base": start_pose.tolist(),
                "result": return_result,
                "measured_tcp_pose_base": env._tcp_pose_base().tolist(),
                "task_status": info["task_status"],
                "switch_angle_rad": float(
                    env.model.get_joint("light_switch_JNT_socket_switch").get_dof_pos(
                        env.data
                    )[0]
                ),
                "first_switch_contact_pair": env._first_switch_contact_pair,
            }
            report["actions"].append(return_record)
            report["observations"]["return_to_start"] = _save_observation(
                artifact_dir, "return_to_start", observation
            )
            report["return_to_start_success"] = bool(return_result.get("success"))
            report["environment_success_after_return"] = info["task_status"][
                "environment_success"
            ]
        else:
            report["return_to_start_success"] = None
            report["environment_success_after_return"] = None

        report["baseline_complete"] = bool(
            environment_success_after_retract is True
            and report["return_to_start_success"] is True
            and report["environment_success_after_return"] is True
        )
        output_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        return report
    finally:
        env.close()


def main() -> int:
    """Run a fixed-pose script baseline and save its report and images."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--robot-state-snapshot", type=Path)
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT
        / "outputs"
        / "ur_light_switch"
        / date.today().isoformat()
        / "script-baseline.json",
    )
    args = parser.parse_args()
    if args.seed < 0:
        parser.error("--seed must be nonnegative")
    report = run_script_baseline(args.output, args.seed, args.robot_state_snapshot)
    print(
        json.dumps(
            {
                "baseline_complete": report["baseline_complete"],
                "environment_success_after_retract": report[
                    "environment_success_after_retract"
                ],
                "return_to_start_success": report["return_to_start_success"],
                "output": str(args.output),
            },
            indent=2,
        ),
        flush=True,
    )
    return 0 if report["baseline_complete"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
