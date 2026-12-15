"""Compare Kp_max=300 critical-damping gains on fast and payload cases."""

import csv
from pathlib import Path

from scripts.control_ur10e import (
    JOINT_NAMES,
    TORQUE_CONTROL_TIMESTEP_S,
    build_gravity_compensation_chains,
    load_joint_effort_limits,
)
from scripts.evaluate_ur3e_critical_damping_gains import (
    build_collision_free_model,
)
from scripts.validate_ur3e_critical_damped_operating_range import (
    PAYLOAD_MASSES_KG,
    build_payload_scene,
    make_gains,
    run_trajectory_case,
)

ROOT = Path(__file__).resolve().parents[1]
OUTPUT_DIR = ROOT / "outputs/ur-torque-control/2026-11-23"
REPORT_PATH = OUTPUT_DIR / "ur3e-kp300-fast-payload.md"
CSV_PATH = OUTPUT_DIR / "ur3e-kp300-fast-payload.csv"
BASELINE_CSV_PATH = OUTPUT_DIR / "ur3e-critical-damped-operating-range.csv"
MAX_KP_NM_PER_RAD = 300.0
FAST_DELTA_RAD = 0.25
FAST_SPEED_FRACTION = 0.9
PAYLOAD_SPEED_FRACTION = 0.25
PAYLOAD_SETTLE_TIME_S = 6.0


def main() -> None:
    base_model, base_data, link_inertias = build_collision_free_model()
    base_model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    _inertia_diagonal, kp, kd = make_gains(
        base_model,
        base_data,
        link_inertias,
        max_kp_nm_per_rad=MAX_KP_NM_PER_RAD,
    )
    limits = load_joint_effort_limits("ur3e")
    chains = build_gravity_compensation_chains(base_model, robot_ids=("ur3e",))
    results: list[dict[str, float | int | str | bool]] = []

    for joint_index, joint_name in enumerate(JOINT_NAMES):
        results.extend(
            run_trajectory_case(
                base_model,
                chains,
                limits,
                kp,
                kd,
                f"fast_{joint_name}_0.25rad_90pct",
                joint_index,
                FAST_SPEED_FRACTION,
                0.0,
                delta_rad=FAST_DELTA_RAD,
            )
        )

    shoulder_lift_index = JOINT_NAMES.index("shoulder_lift_joint")
    for payload_mass_kg in (0.0, *PAYLOAD_MASSES_KG):
        if payload_mass_kg == 0.0:
            model = base_model
            payload_chains = chains
        else:
            model = build_payload_scene(payload_mass_kg)
            payload_chains = build_gravity_compensation_chains(
                model, robot_ids=("ur3e",)
            )
        results.extend(
            run_trajectory_case(
                model,
                payload_chains,
                limits,
                kp,
                kd,
                f"payload_{payload_mass_kg:g}kg_shoulder_lift_25pct",
                shoulder_lift_index,
                PAYLOAD_SPEED_FRACTION,
                payload_mass_kg,
                settle_time_s=PAYLOAD_SETTLE_TIME_S,
            )
        )

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    with CSV_PATH.open("w", encoding="utf-8", newline="") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=list(results[0]))
        writer.writeheader()
        writer.writerows(results)

    with BASELINE_CSV_PATH.open(encoding="utf-8", newline="") as csv_file:
        baseline_results = list(csv.DictReader(csv_file))

    summaries = []
    for case in sorted({str(row["case"]) for row in results}):
        rows = [row for row in results if row["case"] == case]
        baseline_case = case.removeprefix("fast_") if case.startswith("fast_") else case
        baseline_case = baseline_case.replace("_0.25rad_90pct", "_fast_0.25rad_90pct")
        baseline_rows = [
            row for row in baseline_results if row["case"] == baseline_case
        ]
        if not baseline_rows:
            raise RuntimeError(f"Missing Kp_max=200 baseline data for {baseline_case}")
        baseline_peak_error = max(float(row["peak_error_rad"]) for row in baseline_rows)
        peak_error = max(float(row["peak_error_rad"]) for row in rows)
        summaries.append(
            (
                case,
                max(abs(float(row["final_error_rad"])) for row in rows),
                baseline_peak_error,
                peak_error,
                100.0 * (baseline_peak_error - peak_error) / baseline_peak_error,
                max(float(row["peak_velocity_rad_s"]) for row in rows),
                max(
                    float(row["peak_torque_nm"]) / float(row["effort_limit_nm"])
                    for row in rows
                ),
                sum(int(row["saturated_steps"]) for row in rows),
            )
        )

    lines = [
        "# UR3e Kp_max=300 fast-trajectory and payload tests",
        "",
        "The same q=0 link-inertia diagonal method without additional joint inertia and zeta=1 are used as the Kp_max=200 baseline. Only fast trajectories and payload cases are run: each joint moves 0.25 rad at a 90% official-velocity target; shoulder-lift moves at 25% with 0/0.5/1.0 kg synthetic tool0 payload and 6 s settling. No contact test is included.",
        "",
        f"Kp_max={MAX_KP_NM_PER_RAD:g} Nm/rad; Kp={tuple(round(value, 6) for value in kp)} Nm/rad; Kd={tuple(round(value, 6) for value in kd)} Nm·s/rad.",
        "",
        "| Case | Max final abs error (rad) | Kp=200 peak error (rad) | Kp=300 peak error (rad) | Error reduction (%) | Peak speed (rad/s) | Peak torque / limit | Saturated joint-steps |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for row in summaries:
        lines.append(
            f"| {row[0]} | {row[1]:.6g} | {row[2]:.6g} | {row[3]:.6g} | {row[4]:.2f} | {row[5]:.6g} | {row[6]:.4f} | {row[7]} |"
        )
    lines.extend(["", f"Per-joint results: {CSV_PATH.relative_to(ROOT)}."])
    REPORT_PATH.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(REPORT_PATH)


if __name__ == "__main__":
    main()
