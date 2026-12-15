"""Add compiled-model inverse-dynamics torques to a sampled joint trajectory."""

import argparse
import csv
import json
from pathlib import Path

from scripts.control_ur10e import (
    JOINT_NAMES,
    RNEA_METHOD,
    load_joint_effort_limits,
)
from scripts.inverse_dynamics import (
    RneaSolver,
    build_inverse_dynamics_model,
)
from tasks.turn_light_switch.view_scene import build_scene

ROOT = Path(__file__).resolve().parents[1]


def resolve_output_path(path: Path) -> Path:
    resolved = path if path.is_absolute() else ROOT / path
    resolved = resolved.resolve()
    if not resolved.is_relative_to(ROOT / "outputs"):
        raise ValueError("inverse-dynamics artifacts must be written under outputs/")
    resolved.parent.mkdir(parents=True, exist_ok=True)
    return resolved


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trajectory", required=True, type=Path)
    parser.add_argument("--output-json", required=True, type=Path)
    parser.add_argument("--output-csv", required=True, type=Path)
    args = parser.parse_args()

    source_path = (
        args.trajectory if args.trajectory.is_absolute() else ROOT / args.trajectory
    )
    trajectory = json.loads(source_path.read_text(encoding="utf-8"))
    waypoints = trajectory.get("waypoints")
    if not isinstance(waypoints, list) or len(waypoints) < 3:
        raise ValueError("trajectory must contain at least three waypoints")
    if float(trajectory.get("sample_hz", 0.0)) != 500.0:
        raise ValueError(
            "inverse dynamics currently requires 500 Hz trajectory samples"
        )

    model, data = build_scene(actuation_mode="torque")
    model.options.timestep = 0.002
    dynamics_model = build_inverse_dynamics_model(model)
    solver = RneaSolver(model, dynamics_model)
    effort_limits = load_joint_effort_limits("ur10e")
    torque_samples: list[tuple[float, ...]] = []
    for waypoint in waypoints:
        solver.set_positions(data, waypoint["joint_target_rad"])
        torque = solver.torques(
            data,
            waypoint["joint_acceleration_rad_s2"],
            model.options.gravity,
            waypoint["joint_velocity_rad_s"],
        )
        waypoint["joint_feedforward_torque_nm"] = list(torque)
        torque_samples.append(torque)

    trajectory["inverse_dynamics"] = {
        "method": RNEA_METHOD,
        "gravity": "attached_ur10e_link_subtree",
        "payload_joint_assumption": "robotiq_open_pose_fixed_during_arm_trajectory",
        "contact_forces_included": False,
        "link_count": len(dynamics_model.moving_links),
        "armature_kg_m2": list(dynamics_model.armature_kg_m2),
    }
    output_json = resolve_output_path(args.output_json)
    output_csv = resolve_output_path(args.output_csv)
    output_json.write_text(
        json.dumps(trajectory, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    with output_csv.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            ["time_s", *[f"q_{name}_rad" for name in JOINT_NAMES]]
            + [f"qd_{name}_rad_s" for name in JOINT_NAMES]
            + [f"qdd_{name}_rad_s2" for name in JOINT_NAMES]
            + [f"tau_ff_{name}_nm" for name in JOINT_NAMES]
            + [f"effort_fraction_{name}" for name in JOINT_NAMES]
        )
        for waypoint, torques in zip(waypoints, torque_samples, strict=True):
            writer.writerow(
                [waypoint["accept_at_sim_time_s"]]
                + waypoint["joint_target_rad"]
                + waypoint["joint_velocity_rad_s"]
                + waypoint["joint_acceleration_rad_s2"]
                + list(torques)
                + [
                    abs(torque) / limit
                    for torque, limit in zip(torques, effort_limits, strict=True)
                ]
            )
    peak_fraction = [
        max(abs(sample[index]) / effort_limits[index] for sample in torque_samples)
        for index in range(6)
    ]
    print(f"Saved inverse-dynamics trajectory: {output_json.relative_to(ROOT)}")
    print(f"Saved torque curve: {output_csv.relative_to(ROOT)}")
    print(f"Peak effort fractions: {peak_fraction}")


if __name__ == "__main__":
    main()
