"""Inspect assembled UR workcell dynamics assets and MotrixSim models."""

import csv
import math
import xml.etree.ElementTree as ET
from typing import TypedDict

import motrixsim as mx
import numpy as np
import yaml

from scripts.control_ur10e import (
    JOINT_ACTUATOR_SUFFIXES,
    JOINT_NAMES,
    ROBOT_IDS,
    TORQUE_CONTROL_TIMESTEP_S,
    apply_gravity_compensated_pd,
    build_gravity_compensation_chains,
    load_joint_effort_limits,
    load_joint_pd_gains,
    read_joint_state,
)
from scripts.view_ur_workcell_preview import (
    ROOT,
    SCENE_PATH,
    build_workcell,
    entity_map,
    mapping,
)

OUTPUT_DIR = ROOT / "outputs/ur-model-audit/2026-11-24"
REPORT_PATH = OUTPUT_DIR / "ur-dynamics-model-audit.md"
ACTUATOR_CSV_PATH = OUTPUT_DIR / "actuators.csv"
JOINT_CSV_PATH = OUTPUT_DIR / "joints.csv"
SOURCE_CSV_PATH = OUTPUT_DIR / "source-inertials.csv"
LINK_CSV_PATH = OUTPUT_DIR / "compiled-links.csv"
POSITION_MOTION_CSV_PATH = OUTPUT_DIR / "runtime-position-controller-motion.csv"


class ActuatorRow(TypedDict):
    mode: str
    name: str
    type: str
    target_type: str
    target_name: str
    ctrl_lower: float
    ctrl_upper: float
    force_lower: float | str
    force_upper: float | str


class JointRow(TypedDict):
    mode: str
    robot_id: str
    name: str
    dof_position: int
    dof_velocity: int
    range_lower_rad: float
    range_upper_rad: float
    armature: float
    frictionloss: float
    link_mass_kg: float


class SourceInertiaRow(TypedDict):
    asset: str
    dynamic_joints: int
    dynamic_links_with_inertia: int
    dynamic_links_missing_inertia: str
    authored_mass_kg: float


class LinkRow(TypedDict):
    mode: str
    name: str
    parent: str
    mass_kg: float
    center_of_mass_xyz_m: str
    joints: int
    geoms: int


class PositionMotionRow(TypedDict):
    case: str
    duration_s: float
    timestep_s: float
    initial_joints_rad: str
    target_joints_rad: str
    max_target_delta_rad: float
    max_actual_displacement_rad: float
    max_final_error_rad: float


def finite_vector(values: object) -> tuple[float, ...]:
    vector = tuple(float(value) for value in np.asarray(values).reshape(-1))
    if not all(math.isfinite(value) for value in vector):
        raise ValueError(f"Non-finite vector in model audit: {vector}")
    return vector


def source_inertia_summary() -> list[SourceInertiaRow]:
    scene_config = mapping(yaml.safe_load(SCENE_PATH.read_text()), "scene")
    entities = entity_map(scene_config)
    asset_ids = ("ur10e", "ur3e", "robotiq_2f85")
    rows: list[SourceInertiaRow] = []
    for asset_id in asset_ids:
        asset_path = (SCENE_PATH.parent / str(entities[asset_id]["asset"])).resolve()
        root = ET.parse(asset_path).getroot()
        dynamic_links: list[str] = []
        inertial_links: set[str] = set()
        authored_mass_kg = 0.0
        if root.tag == "robot":
            for joint in root.findall("joint"):
                if joint.get("type") == "fixed":
                    continue
                child = joint.find("child")
                if child is not None and child.get("link") is not None:
                    dynamic_links.append(str(child.get("link")))
            for link in root.findall("link"):
                inertial = link.find("inertial")
                if inertial is None:
                    continue
                mass = inertial.find("mass")
                if mass is None or mass.get("value") is None:
                    continue
                link_name = str(link.get("name"))
                inertial_links.add(link_name)
                authored_mass_kg += float(mass.get("value"))
        else:
            for body in root.findall(".//worldbody//body"):
                if body.find("joint") is not None:
                    dynamic_links.append(str(body.get("name")))
                inertial = body.find("inertial")
                if inertial is None or inertial.get("mass") is None:
                    continue
                body_name = str(body.get("name"))
                inertial_links.add(body_name)
                authored_mass_kg += float(inertial.get("mass"))
        missing = sorted(set(dynamic_links) - inertial_links)
        rows.append(
            {
                "asset": asset_id,
                "dynamic_joints": len(dynamic_links),
                "dynamic_links_with_inertia": len(set(dynamic_links) & inertial_links),
                "dynamic_links_missing_inertia": ";".join(missing),
                "authored_mass_kg": authored_mass_kg,
            }
        )
    return rows


def audit_mode(
    mode: str,
) -> tuple[dict[str, object], list[ActuatorRow], list[JointRow], list[LinkRow]]:
    actuation_mode = "torque" if mode == "torque" else "position"
    model, data = build_workcell(actuation_mode=actuation_mode)
    mx.forward_kinematic(model, data)

    link_masses = [float(link.mass) for link in model.links]
    if not all(math.isfinite(value) and value >= 0.0 for value in link_masses):
        raise ValueError(f"Invalid link mass in {mode} model")
    total_mass = sum(link_masses)
    mass_by_robot = {
        robot_id: sum(
            float(link.mass)
            for link in model.links
            if link.name is not None and link.name.startswith(f"{robot_id}_")
        )
        for robot_id in ROBOT_IDS
    }
    finite_com_links = 0
    link_rows: list[LinkRow] = []
    for link in model.links:
        com = finite_vector(link.center_of_mass)
        if len(com) != 3:
            raise ValueError(f"Invalid COM on link {link.name}")
        finite_com_links += 1
        link_rows.append(
            {
                "mode": mode,
                "name": str(link.name),
                "parent": "none" if link.parent is None else str(link.parent.name),
                "mass_kg": float(link.mass),
                "center_of_mass_xyz_m": ",".join(f"{value:.9g}" for value in com),
                "joints": link.num_joints,
                "geoms": len(link.geoms),
            }
        )

    actuator_rows: list[ActuatorRow] = []
    target_counts: dict[tuple[str, str], int] = {}
    for actuator in model.actuators:
        if actuator.name is None:
            continue
        target = (str(actuator.target_type), str(actuator.target_name))
        target_counts[target] = target_counts.get(target, 0) + 1
        index = model.get_actuator_index(actuator.name)
        if index is None:
            raise ValueError(f"Missing compiled actuator index for {actuator.name}")
        ctrl_lower = float(model.actuator_ctrl_limits[0, index])
        ctrl_upper = float(model.actuator_ctrl_limits[1, index])
        if actuator.force_range is None:
            force_lower: float | str = "unset"
            force_upper: float | str = "unset"
        else:
            force_lower = float(actuator.force_range[0])
            force_upper = float(actuator.force_range[1])
        actuator_rows.append(
            {
                "mode": mode,
                "name": actuator.name,
                "type": str(actuator.typ),
                "target_type": target[0],
                "target_name": target[1],
                "ctrl_lower": ctrl_lower,
                "ctrl_upper": ctrl_upper,
                "force_lower": force_lower,
                "force_upper": force_upper,
            }
        )

    duplicated_targets = {
        target: count for target, count in target_counts.items() if count > 1
    }
    if duplicated_targets:
        raise ValueError(
            f"Multiple actuators target the same joint in {mode}: {duplicated_targets}"
        )

    joint_rows: list[JointRow] = []
    robot_actuator_types: dict[str, list[str]] = {}
    effort_ranges_match = True
    for robot_id in ROBOT_IDS:
        all_axis_actuator_names = {
            f"{robot_id}_{suffix}" for suffix in JOINT_ACTUATOR_SUFFIXES
        }
        expected_actuator_names = (
            set()
            if mode == "position" and robot_id == "ur3e"
            else all_axis_actuator_names
        )
        compiled_by_name = {
            row["name"]: row
            for row in actuator_rows
            if row["name"] in all_axis_actuator_names
        }
        if set(compiled_by_name) != expected_actuator_names:
            raise ValueError(
                f"Six-axis actuator set is incomplete for {robot_id} ({mode})"
            )
        robot_actuator_types[robot_id] = sorted(
            {str(compiled_by_name[name]["type"]) for name in expected_actuator_names}
        )
        limits = load_joint_effort_limits(robot_id)
        for joint_index, joint_name in enumerate(JOINT_NAMES):
            qualified_name = f"{robot_id}_{joint_name}"
            joint = model.get_joint(qualified_name)
            if joint is None:
                raise ValueError(f"Missing joint {qualified_name} in {mode} model")
            if joint.num_dof_pos != 1 or joint.num_dof_vel != 1:
                raise ValueError(f"Expected scalar DoF for {qualified_name}")
            joint_range = tuple(
                float(value) for value in np.asarray(joint.range).reshape(-1)
            )
            if len(joint_range) != 2 or any(math.isnan(value) for value in joint_range):
                raise ValueError(
                    f"Invalid joint range for {qualified_name}: {joint_range}"
                )
            lower, upper = joint_range
            if expected_actuator_names:
                actuator_row = compiled_by_name[
                    f"{robot_id}_{JOINT_ACTUATOR_SUFFIXES[joint_index]}"
                ]
            if mode == "torque":
                actuator_row = compiled_by_name[
                    f"{robot_id}_{JOINT_ACTUATOR_SUFFIXES[joint_index]}"
                ]
                expected = limits[joint_index]
                effort_lower = actuator_row["force_lower"]
                effort_upper = actuator_row["force_upper"]
                effort_ranges_match &= (
                    isinstance(effort_lower, (int, float))
                    and isinstance(effort_upper, (int, float))
                    and math.isclose(float(effort_lower), -expected, abs_tol=1e-8)
                    and math.isclose(float(effort_upper), expected, abs_tol=1e-8)
                    and math.isclose(
                        float(actuator_row["ctrl_lower"]), -expected, abs_tol=1e-8
                    )
                    and math.isclose(
                        float(actuator_row["ctrl_upper"]), expected, abs_tol=1e-8
                    )
                )
            joint_rows.append(
                {
                    "mode": mode,
                    "robot_id": robot_id,
                    "name": qualified_name,
                    "dof_position": joint.num_dof_pos,
                    "dof_velocity": joint.num_dof_vel,
                    "range_lower_rad": lower,
                    "range_upper_rad": upper,
                    "armature": float(joint.armature),
                    "frictionloss": float(joint.frictionloss),
                    "link_mass_kg": float(joint.link.mass),
                }
            )

    if mode == "torque" and not effort_ranges_match:
        raise ValueError(
            "Torque actuator ctrlrange/forcerange mismatch configured effort limits"
        )

    options = model.options
    gravity = finite_vector(options.gravity)
    contact_geoms = sum(not bool(geom.visual_only) for geom in model.geoms)
    visual_geoms = model.num_geoms - contact_geoms
    initial_contacts = int(model.get_contact_query(data).num_contacts)
    summary: dict[str, object] = {
        "mode": mode,
        "gravity_m_s2": list(gravity),
        "timestep_s": float(options.timestep),
        "disable_gravity": bool(options.disable_gravity),
        "disable_contacts": bool(options.disable_contacts),
        "solver_tolerance": float(options.solver_tolerance),
        "max_iterations": int(options.max_iterations),
        "num_joints": int(model.num_joints),
        "num_dof_pos": int(model.num_dof_pos),
        "num_dof_vel": int(model.num_dof_vel),
        "num_links": int(model.num_links),
        "num_bodies": int(model.num_bodies),
        "num_geoms": int(model.num_geoms),
        "num_contact_geoms": contact_geoms,
        "num_visual_only_geoms": visual_geoms,
        "num_actuators": int(model.num_actuators),
        "num_sensors": int(model.num_sensors),
        "positive_mass_links": sum(value > 0.0 for value in link_masses),
        "zero_mass_links": sum(value == 0.0 for value in link_masses),
        "total_link_mass_kg": total_mass,
        "mass_by_robot_prefix_kg": mass_by_robot,
        "links_with_finite_com": finite_com_links,
        "robot_six_axis_actuator_types": robot_actuator_types,
        "initial_contact_count": initial_contacts,
        "contact_force_reports_enabled": bool(model.reports.contact_forces),
        "control_force_ranges_match_effort_yaml": effort_ranges_match
        if mode == "torque"
        else "n/a",
    }
    return summary, actuator_rows, joint_rows, link_rows


def check_ur10e_position_target_response() -> list[PositionMotionRow]:
    """Compare a small UR10e target step with an initial-pose hold under PD control."""

    def run_case(case_name: str, shoulder_lift_delta_rad: float) -> PositionMotionRow:
        model, data = build_workcell(actuation_mode="torque")
        model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
        chains = build_gravity_compensation_chains(model)
        initial_positions = {
            robot_id: read_joint_state(model, data, robot_id)[0]
            for robot_id in ROBOT_IDS
        }
        target = list(initial_positions["ur10e"])
        target[1] += shoulder_lift_delta_rad
        kp, kd = load_joint_pd_gains("ur10e")
        ur3e_kp, ur3e_kd = load_joint_pd_gains("ur3e")
        limits = load_joint_effort_limits("ur10e")
        ur3e_limits = load_joint_effort_limits("ur3e")
        peak_displacement = 0.0
        step_count = round(0.5 / TORQUE_CONTROL_TIMESTEP_S)
        for _ in range(step_count):
            apply_gravity_compensated_pd(
                model, data, chains["ur10e"], "ur10e", target, kp, kd, limits
            )
            apply_gravity_compensated_pd(
                model,
                data,
                chains["ur3e"],
                "ur3e",
                initial_positions["ur3e"],
                ur3e_kp,
                ur3e_kd,
                ur3e_limits,
            )
            mx.step(model, data)
            positions, velocities = read_joint_state(model, data, "ur10e")
            if not all(math.isfinite(value) for value in (*positions, *velocities)):
                raise ValueError(f"Non-finite state in UR10e PD probe: {case_name}")
            peak_displacement = max(
                peak_displacement,
                *(
                    abs(positions[index] - initial_positions["ur10e"][index])
                    for index in range(6)
                ),
            )
        final_positions, _final_velocity = read_joint_state(model, data, "ur10e")
        return {
            "case": case_name,
            "duration_s": step_count * TORQUE_CONTROL_TIMESTEP_S,
            "timestep_s": TORQUE_CONTROL_TIMESTEP_S,
            "initial_joints_rad": ",".join(
                f"{value:.9g}" for value in initial_positions["ur10e"]
            ),
            "target_joints_rad": ",".join(f"{value:.9g}" for value in target),
            "max_target_delta_rad": max(
                abs(target[index] - initial_positions["ur10e"][index])
                for index in range(6)
            ),
            "max_actual_displacement_rad": peak_displacement,
            "max_final_error_rad": max(
                abs(target[index] - final_positions[index]) for index in range(6)
            ),
        }

    return [
        run_case("initial_pose_hold", 0.0),
        run_case("shoulder_lift_step_0p01_rad", 0.01),
    ]


def main() -> None:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    source_rows = source_inertia_summary()
    audit_results = [audit_mode("position"), audit_mode("torque")]
    position_motion_rows = check_ur10e_position_target_response()
    report_lines = [
        "# UR workcell dynamics-model audit",
        "",
        "The static-preview position model and torque-controlled workcell model were built from the project manifest with MotrixSim 0.10.0. The report separates successful model assembly from physical-model fidelity; a successful build does not establish a fully identified real-robot model.",
        "",
        "## Compiled model summaries",
        "",
        "| Mode | Joints | Position/velocity DoF | Links | Geoms (contact/visual-only) | Actuators | Sensors | Total link mass (kg) | Initial contacts | Gravity (m/s²) | Timestep (s) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|",
    ]
    for summary, _actuators, _joints, _links in audit_results:
        gravity = summary["gravity_m_s2"]
        report_lines.append(
            f"| {summary['mode']} | {summary['num_joints']} | {summary['num_dof_pos']}/{summary['num_dof_vel']} | {summary['num_links']} | {summary['num_contact_geoms']}/{summary['num_visual_only_geoms']} | {summary['num_actuators']} | {summary['num_sensors']} | {summary['total_link_mass_kg']:.3f} | {summary['initial_contact_count']} | {gravity} | {summary['timestep_s']:.4f} |"
        )
        mass_prefixes = summary["mass_by_robot_prefix_kg"]
        report_lines.append(
            f"\n`{summary['mode']}` link-mass subtotal by attached robot prefix: UR10e `{mass_prefixes['ur10e']:.3f} kg`, UR3e `{mass_prefixes['ur3e']:.3f} kg`. The scene total also includes the table, fixtures, camera bodies, and gripper."
        )
    report_lines.extend(
        [
            "",
            "The six named axes on each robot compile to scalar DoFs. The torque workcell installs one bounded motor actuator per UR axis; range assertions compare both control and force ranges with `joint_effort_limits.yaml`. The position workcell retains the UR10e asset position servos for static preview and asset inspection only. No joint has duplicate actuators. Per-actuator and per-joint tables are in the adjacent CSV files.",
            "",
            "The dynamic position-target path uses the gravity-compensated PD controller, motor actuators, YAML gains and 2 ms step. A 0.5 s comparison of an initial-pose hold and a `+0.01 rad` UR10e shoulder-lift target is recorded below.",
            "",
            "| Case | Max target change (rad) | Max actual displacement from initial (rad) | Final error to command (rad) |",
            "|---|---:|---:|---:|",
            *[
                f"| {row['case']} | {row['max_target_delta_rad']:.6g} | {row['max_actual_displacement_rad']:.6g} | {row['max_final_error_rad']:.6g} |"
                for row in position_motion_rows
            ],
            "",
            "## Authored source inertias",
            "",
            "| Asset | Dynamic joint children/bodies | Dynamic links with authored inertia | Missing dynamic inertia | Summed authored mass (kg) |",
            "|---|---:|---:|---|---:|",
        ]
    )
    for row in source_rows:
        report_lines.append(
            f"| {row['asset']} | {row['dynamic_joints']} | {row['dynamic_links_with_inertia']} | {row['dynamic_links_missing_inertia'] or 'none'} | {row['authored_mass_kg']:.6g} |"
        )
    report_lines.extend(
        [
            "",
            "## Model scope and omissions",
            "",
            "The assembled model includes UR joint kinematics and authored link mass/COM/inertia, gravity, fixed scene attachments, configured actuators, collision geometry, and MotrixSim contact solving. UR3e inertias are from the retained Universal Robots description; UR10e inertias and its 0.1 kg·m² joint armature are from the retained Menagerie-derived MJCF. The attached gripper, cameras, and fixtures contribute the inertial values authored in their asset files. The 38.739 kg compiled link-mass sum excludes world-fixed root/base and disc-mount masses: source files author 4.0 kg for UR10e base, 2.0 kg for UR3e base-link inertia, 4.343 kg for the UR10e disc and 1.696 kg for the UR3e disc, while those fixed links compile with zero mass. Their static support reactions are outside this articulated dynamics model.",
            "",
            "The model is not a full-fidelity real-robot plant: UR joint damping and Coulomb friction are deliberately zero; UR3e has no identified rotor inertia; UR10e armature is an upstream simulation assumption; the controller is gravity-compensated PD without Coriolis/centrifugal feedforward; transmissions, motor current/thermal behavior, backlash/compliance, control latency, and real contact calibration are not modeled. MotrixSim reports URDF velocity limits as unsupported; configured velocity limits are not hard-clamped on actual joint velocity. UR10e collision uses simplified primitives, and the optical table collision envelope is a solid box despite visual through-holes. Render cameras are present, while the physics model reports zero physical sensors. These model boundaries are recorded in the control design.",
            "",
            "## Runtime settings",
            "",
            "`build_workcell` returns a 10 ms default physics timestep. The real-time control entry point and dataset recorder use 2 ms (500 Hz) for the validated UR joint controller. Dataset sample rates remain independently configured. Callers that directly build a torque-mode workcell must apply the configured 2 ms timestep themselves.",
            "",
        ]
    )
    for summary, _actuators, _joints, _links in audit_results:
        report_lines.append(
            f"- `{summary['mode']}`: gravity enabled `{not summary['disable_gravity']}`, contacts enabled `{not summary['disable_contacts']}`, solver tolerance `{summary['solver_tolerance']}`, max iterations `{summary['max_iterations']}`, initial contacts `{summary['initial_contact_count']}`."
        )
    report_lines.extend(
        [
            "",
            f"Source inertia table: `{SOURCE_CSV_PATH.relative_to(ROOT)}`.",
            f"Compiled actuator table: `{ACTUATOR_CSV_PATH.relative_to(ROOT)}`.",
            f"Compiled UR joint table: `{JOINT_CSV_PATH.relative_to(ROOT)}`.",
            f"Compiled link mass/COM table: `{LINK_CSV_PATH.relative_to(ROOT)}`.",
            f"UR10e runtime position-controller comparison: `{POSITION_MOTION_CSV_PATH.relative_to(ROOT)}`.",
        ]
    )
    REPORT_PATH.write_text("\n".join(report_lines) + "\n", encoding="utf-8")

    for path, rows in (
        (
            ACTUATOR_CSV_PATH,
            [
                row
                for _summary, actuators, _joints, _links in audit_results
                for row in actuators
            ],
        ),
        (
            JOINT_CSV_PATH,
            [
                row
                for _summary, _actuators, joints, _links in audit_results
                for row in joints
            ],
        ),
        (
            LINK_CSV_PATH,
            [
                row
                for _summary, _actuators, _joints, links in audit_results
                for row in links
            ],
        ),
        (POSITION_MOTION_CSV_PATH, position_motion_rows),
        (SOURCE_CSV_PATH, source_rows),
    ):
        with path.open("w", encoding="utf-8", newline="") as output:
            writer = csv.DictWriter(output, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    print(REPORT_PATH)


if __name__ == "__main__":
    main()
