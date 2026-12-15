"""Plot inverse-dynamics feedforward, PD correction and applied torque from MCAP."""

import argparse
import json
from datetime import date
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from scripts.record_dataset import iter_mcap_messages

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MCAP = (
    ROOT / "outputs/turn_light_switch/2026-11-24/23ab339357844f6397c360d9091f0d65.mcap"
)
DEFAULT_OUTPUT = (
    ROOT
    / "outputs/cartesian-trajectory"
    / date.today().isoformat()
    / "ur10e-inverse-dynamics-torque.png"
)
JOINTS = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)
LIMITS_NM = (330.0, 330.0, 150.0, 54.0, 54.0, 54.0)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mcap", type=Path, default=DEFAULT_MCAP)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--nominal-end-s", type=float, default=1.01)
    args = parser.parse_args()
    samples: list[tuple[float, dict[str, list[float]]]] = []
    for _, log_time, data in iter_mcap_messages(args.mcap, ("/robots/ur10e/torque",)):
        samples.append((log_time / 1_000_000_000, json.loads(data)))
    if not samples:
        parser.error("MCAP must contain UR10e torque messages")

    times = np.asarray([time_s for time_s, _ in samples])
    fig, axes = plt.subplots(6, 1, figsize=(13, 15), sharex=True)
    fig.suptitle(
        "UR10e inverse-dynamics feedforward with PD correction\n"
        "Vertical line marks nominal end of motion",
        fontsize=14,
        y=0.995,
    )
    for index, (joint, axis) in enumerate(zip(JOINTS, axes, strict=True)):
        feedforward = np.asarray(
            [sample["feedforward_torque_nm"][index] for _, sample in samples]
        )
        feedback = np.asarray(
            [sample["feedback_torque_nm"][index] for _, sample in samples]
        )
        applied = np.asarray(
            [sample["applied_torque_nm"][index] for _, sample in samples]
        )
        limit = LIMITS_NM[index]
        axis.plot(
            times,
            feedforward,
            color="#2864a5",
            lw=1.1,
            label="inverse-dynamics feedforward",
        )
        axis.plot(times, feedback, color="#d69227", lw=1.0, label="PD correction")
        axis.plot(times, applied, color="#d64f45", lw=1.2, label="applied after clamp")
        torque_extent = max(
            float(np.max(np.abs(applied))), float(np.max(np.abs(feedforward))), 1.0
        )
        axis.set_ylim(-1.25 * torque_extent, 1.25 * torque_extent)
        axis.text(
            0.99,
            0.9,
            f"limit ±{limit:g} Nm",
            transform=axis.transAxes,
            ha="right",
            va="top",
            fontsize=8,
            color="#555555",
        )
        axis.axvline(args.nominal_end_s, color="#777777", linestyle=":", lw=0.9)
        axis.set_ylabel(f"{joint}\ntorque (Nm)")
        axis.grid(True, alpha=0.25)
        if index == 0:
            axis.legend(loc="best", fontsize=8, ncol=3)
    axes[-1].set_xlabel("simulation time (s)")
    fig.tight_layout(rect=(0, 0, 1, 0.98))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=180)
    print(args.output)


if __name__ == "__main__":
    main()
