"""Plot action/state position and velocity references from the MCAP test."""

import argparse
import json
from datetime import date
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from scripts.record_dataset import iter_mcap_messages

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MCAP = (
    ROOT / "outputs/turn_light_switch/2026-11-24/27102722e6484998bba40221a2cce820.mcap"
)
DEFAULT_OUTPUT = (
    ROOT
    / "outputs/cartesian-trajectory"
    / date.today().isoformat()
    / "ur10e-joint-action-state.png"
)
JOINTS = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mcap", type=Path, default=DEFAULT_MCAP)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--nominal-end-s", type=float, default=0.61)
    args = parser.parse_args()
    actions: dict[float, dict[str, object]] = {}
    states: dict[float, dict[str, object]] = {}
    topics = ("/robots/ur10e/action", "/robots/ur10e/state")
    for topic, log_time, data in iter_mcap_messages(args.mcap, topics):
        time_s = log_time / 1_000_000_000
        payload = json.loads(data)
        if topic.endswith("/action"):
            actions[time_s] = payload["command"]
        else:
            states[time_s] = payload

    if not actions or not states:
        parser.error("MCAP must contain UR10e action and state messages")

    times = np.asarray(sorted(states))
    action_times = np.asarray(sorted(actions))
    fig, axes = plt.subplots(6, 2, figsize=(15, 17), sharex=True)
    fig.suptitle(
        "UR10e joint action references and measured state\n"
        f"Vertical line marks {args.nominal_end_s:.2f} s nominal end",
        fontsize=15,
        y=0.995,
    )
    for index, joint in enumerate(JOINTS):
        pos_ax, vel_ax = axes[index]
        joint_index = index
        q_action = np.asarray(
            [actions[t]["joint_target_rad"][joint_index] for t in action_times]
        )
        qd_action = np.asarray(
            [actions[t]["joint_velocity_rad_s"][joint_index] for t in action_times]
        )
        q_state = np.asarray(
            [states[t]["joint_position_rad"][joint_index] for t in times]
        )
        qd_state = np.asarray(
            [states[t]["joint_velocity_rad_s"][joint_index] for t in times]
        )
        pos_ax.plot(
            action_times,
            q_action,
            drawstyle="steps-post",
            color="#2864a5",
            lw=1.5,
            label="action q_des",
        )
        pos_ax.plot(times, q_state, color="#d66b28", lw=1.4, label="state q")
        pos_ax.set_ylabel(f"{joint}\nposition (rad)")
        pos_ax.grid(True, alpha=0.25)
        vel_ax.plot(
            action_times,
            qd_action,
            drawstyle="steps-post",
            color="#2864a5",
            lw=1.5,
            label="action qd_des",
        )
        vel_ax.plot(times, qd_state, color="#d66b28", lw=1.4, label="state qd")
        vel_ax.set_ylabel("velocity (rad/s)")
        vel_ax.grid(True, alpha=0.25)
        for axis in (pos_ax, vel_ax):
            axis.axvline(args.nominal_end_s, color="#555555", linestyle="--", lw=1)
        if index == 0:
            pos_ax.legend(loc="best", fontsize=8)
            vel_ax.legend(loc="best", fontsize=8)
    axes[-1, 0].set_xlabel("simulation time (s)")
    axes[-1, 1].set_xlabel("simulation time (s)")
    fig.tight_layout(rect=(0, 0, 1, 0.98))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=180)
    print(args.output)


if __name__ == "__main__":
    main()
