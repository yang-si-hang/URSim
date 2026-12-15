"""Run the established workcell torque baseline for a longer duration."""

import csv

from scripts.validate_ur3e_extended_motion_contact import (
    ROOT,
    run_workcell_contact_repeats,
)

OUTPUT_DIR = ROOT / "outputs/ur-torque-control/2026-11-24"
CSV_PATH = OUTPUT_DIR / "ur3e-workcell-long-dynamics.csv"
REPORT_PATH = OUTPUT_DIR / "ur3e-workcell-long-dynamics.md"
CYCLE_COUNT = 60


def main() -> None:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    row = run_workcell_contact_repeats(cycle_count=CYCLE_COUNT)
    with CSV_PATH.open("w", encoding="utf-8", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(row))
        writer.writeheader()
        writer.writerow(row)

    lines = [
        "# UR torque-control long workcell run",
        "",
        "This run extends the established full-workcell baseline: UR3e shoulder-lift alternates between its initial target and +0.01 rad for 0.5 s each at 500 Hz; UR10e remains at gravity-compensated hold. Both robots use the current configured gains/limits. Link contact-force reporting is enabled for aggregate wrench and runtime measurements.",
        "",
        f"Duration: {row['duration_s']:.1f} s; cycles: {row['cycles']}; initial/max contacts: {row['initial_contacts']}/{row['max_contacts']}; peak tracking error: {row['peak_tracking_error_rad']:.6g} rad; final error: {row['final_error_max_rad']:.6g} rad; final speed: {row['final_speed_max_rad_s']:.6g} rad/s.",
        f"Peak effort fraction: {row['peak_effort_fraction']:.4f}; saturated joint-steps: {row['saturated_joint_steps']}; peak link net force/moment: {row['peak_link_net_force_n']:.3f} N / {row['peak_link_net_moment_nm']:.3f} N·m.",
        f"Instrumented wall time: {row['wall_time_s']:.3f} s; local real-time factor: {row['real_time_factor']:.3f}. This includes controller and contact-wrench query overhead and is a host-specific observation.",
        "",
        "This run characterizes the existing small-motion workcell baseline. The reported real-time factor includes logging overhead and is host-specific.",
        "",
        f"Machine-readable result: `{CSV_PATH.relative_to(ROOT)}`.",
    ]
    REPORT_PATH.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(REPORT_PATH)


if __name__ == "__main__":
    main()
