"""Evaluate critical-damping UR10e gains on isolated payload and fast-motion cases."""

import csv
import math
from pathlib import Path

import motrixsim as mx
import numpy as np
import yaml

from scripts.control_ur10e import (
    JOINT_NAMES,
    TORQUE_CONTROL_TIMESTEP_S,
    GravityCompensationChain,
    apply_gravity_compensated_pd,
    build_gravity_compensation_chains,
    configure_torque_actuators,
    load_joint_effort_limits,
    load_joint_pd_gains,
    read_joint_state,
)
from scripts.view_ur_workcell_preview import (
    SCENE_PATH,
    asset_path,
    entity_map,
    mapping,
)

ROOT = Path(__file__).resolve().parents[1]
OUTPUT_DIR = ROOT / "outputs/ur-torque-control/2026-11-23"
REPORT_PATH = OUTPUT_DIR / "ur10e-isolated-load-fast-critical-damping.md"
CSV_PATH = OUTPUT_DIR / "ur10e-isolated-load-fast-critical-damping.csv"
PAYLOAD_MASSES_KG = (0.5, 1.0)
PAYLOAD_SIDE_M = 0.1
PAYLOAD_COM_OFFSET_M = 0.08
LOAD_STEP_RAD = 0.01
LOAD_SETTLE_TIME_S = 6.0
FAST_DELTA_RAD = 0.25
FAST_SPEED_FRACTION = 0.9
FAST_SETTLE_TIME_S = 0.5
JOINT_SPEED_LIMITS_RAD_S = (
    math.radians(120.0),
    math.radians(120.0),
    math.radians(180.0),
    math.radians(180.0),
    math.radians(180.0),
    math.radians(180.0),
)

JointResult = dict[str, float | int | str]


def initial_joint_positions() -> tuple[float, ...]:
    """Read the confirmed UR10e workcell pose for the isolated robot model."""
    scene = mapping(yaml.safe_load(SCENE_PATH.read_text(encoding="utf-8")), "scene")
    ur10e = entity_map(scene)["ur10e"]
    raw_positions = ur10e.get("initial_joint_positions_rad")
    if not isinstance(raw_positions, list) or len(raw_positions) != len(JOINT_NAMES):
        raise ValueError("UR10e scene config must contain six initial joint positions")
    if not all(isinstance(value, (int, float)) for value in raw_positions):
        raise TypeError("UR10e initial joint positions must be numeric")
    positions = tuple(float(value) for value in raw_positions)
    if not all(math.isfinite(value) for value in positions):
        raise ValueError("UR10e initial joint positions must be finite")
    return positions


def build_isolated_ur10e(
    payload_mass_kg: float,
) -> tuple[mx.SceneModel, mx.SceneData, tuple[float, ...]]:
    """Build only UR10e and an optional synthetic inertial load on tool0."""
    if payload_mass_kg < 0.0 or not math.isfinite(payload_mass_kg):
        raise ValueError("Payload mass must be finite and non-negative")
    scene = mapping(yaml.safe_load(SCENE_PATH.read_text(encoding="utf-8")), "scene")
    ur10e_entity = entity_map(scene)["ur10e"]
    robot = mx.msd.from_file(str(asset_path(ur10e_entity)))
    if payload_mass_kg > 0.0:
        pending_links = [body.link for body in robot.hierarchy.bodies]
        tool_link: mx.msd.Link | None = None
        while pending_links:
            link = pending_links.pop()
            pending_links.extend(link.children)
            if link.name == "tool0":
                tool_link = link
                break
        if tool_link is None:
            raise ValueError("UR10e source asset has no tool0 link")
        tool_link.inertial.mass = payload_mass_kg
        tool_link.inertial.pos = np.asarray(
            (0.0, 0.0, PAYLOAD_COM_OFFSET_M), dtype=np.float32
        )
        tool_link.inertial.orientation = np.asarray(
            (0.0, 0.0, 0.0, 1.0), dtype=np.float32
        )
        tool_link.inertial.diag_inertia = np.full(
            3, payload_mass_kg * PAYLOAD_SIDE_M**2 / 6.0, dtype=np.float32
        )

    configure_torque_actuators(robot, "ur10e")
    pending_links = [body.link for body in robot.hierarchy.bodies]
    while pending_links:
        link = pending_links.pop()
        link.disable_self_collision = True
        for geom in link.geoms:
            geom.collision_mask = mx.msd.CollisionMask.non_collidable()
        pending_links.extend(link.children)

    world = mx.msd.World()
    world.attach(robot, other_translation=(0.0, 0.0, 0.0), other_prefix="ur10e_")
    model = world.build()
    model.options.timestep = TORQUE_CONTROL_TIMESTEP_S
    data = mx.SceneData(model)
    start_positions = initial_joint_positions()
    for joint_name, position in zip(JOINT_NAMES, start_positions, strict=True):
        joint = model.get_joint(f"ur10e_{joint_name}")
        if joint is None:
            raise ValueError(f"Missing UR10e joint {joint_name}")
        joint.set_dof_pos(data, [position])
        if not math.isclose(float(joint.armature), 0.1, rel_tol=0.0, abs_tol=1e-6):
            raise ValueError(f"Expected MJCF armature 0.1 on {joint_name}")
    mx.forward_kinematic(model, data)
    if int(model.get_contact_query(data).num_contacts) != 0:
        raise RuntimeError("Isolated UR10e model has initial contacts")
    if payload_mass_kg > 0.0:
        tool_link = model.get_link("ur10e_tool0")
        if tool_link is None or not math.isclose(
            float(tool_link.mass), payload_mass_kg, rel_tol=0.0, abs_tol=1e-6
        ):
            raise RuntimeError("Compiled model did not include the configured payload")
    return model, data, start_positions


def run_case(
    model: mx.SceneModel,
    data: mx.SceneData,
    chains: tuple[GravityCompensationChain, ...],
    start_positions: tuple[float, ...],
    *,
    case_name: str,
    payload_mass_kg: float,
    active_joint_index: int,
    target_delta_rad: float,
    move_duration_s: float,
    settle_time_s: float,
    peak_target_speed_rad_s: float,
) -> list[JointResult]:
    """Run one rest-to-rest quintic move and collect per-joint response metrics."""
    kp, kd = load_joint_pd_gains("ur10e")
    limits = load_joint_effort_limits("ur10e")
    target = list(start_positions)
    target[active_joint_index] += target_delta_rad
    step_count = math.ceil(
        (move_duration_s + settle_time_s) / TORQUE_CONTROL_TIMESTEP_S
    )
    peak_error = [0.0] * 6
    peak_speed = [0.0] * 6
    peak_torque = [0.0] * 6
    saturated_steps = [0] * 6
    max_contacts = 0

    for step_index in range(step_count):
        time_s = step_index * TORQUE_CONTROL_TIMESTEP_S
        if move_duration_s > 0.0 and time_s < move_duration_s:
            phase = time_s / move_duration_s
            blend = 10.0 * phase**3 - 15.0 * phase**4 + 6.0 * phase**5
            blend_rate = (
                30.0 * phase**2 - 60.0 * phase**3 + 30.0 * phase**4
            ) / move_duration_s
            desired = [
                start + (target_position - start) * blend
                for start, target_position in zip(start_positions, target, strict=True)
            ]
            desired_velocity = [0.0] * 6
            desired_velocity[active_joint_index] = target_delta_rad * blend_rate
        else:
            desired = target
            desired_velocity = [0.0] * 6

        torques = apply_gravity_compensated_pd(
            model,
            data,
            chains,
            "ur10e",
            desired,
            kp,
            kd,
            limits,
            desired_velocity_rad_s=desired_velocity,
        )
        positions, velocities = read_joint_state(model, data, "ur10e")
        if not all(
            math.isfinite(value) for value in (*positions, *velocities, *torques)
        ):
            raise RuntimeError(f"Non-finite state in {case_name}")
        for index in range(6):
            if move_duration_s > 0.0 or step_index > 0:
                peak_error[index] = max(
                    peak_error[index], abs(desired[index] - positions[index])
                )
            peak_speed[index] = max(peak_speed[index], abs(velocities[index]))
            peak_torque[index] = max(peak_torque[index], abs(torques[index]))
            saturated_steps[index] += int(abs(torques[index]) >= limits[index] - 1e-8)
        mx.step(model, data)
        contacts = int(model.get_contact_query(data).num_contacts)
        max_contacts = max(max_contacts, contacts)
        if contacts:
            raise RuntimeError(f"Unexpected contact in isolated case {case_name}")

    final_positions, final_velocities = read_joint_state(model, data, "ur10e")
    return [
        {
            "case": case_name,
            "payload_mass_kg": payload_mass_kg,
            "active_joint": JOINT_NAMES[active_joint_index],
            "target_delta_rad": target_delta_rad,
            "target_peak_speed_rad_s": peak_target_speed_rad_s,
            "joint": JOINT_NAMES[index],
            "peak_error_rad": peak_error[index],
            "final_error_rad": target[index] - final_positions[index],
            "peak_speed_rad_s": peak_speed[index],
            "final_speed_rad_s": final_velocities[index],
            "peak_torque_nm": peak_torque[index],
            "effort_limit_nm": limits[index],
            "peak_effort_fraction": peak_torque[index] / limits[index],
            "saturated_steps": saturated_steps[index],
            "max_contacts": max_contacts,
        }
        for index in range(6)
    ]


def run_payload_cases() -> list[JointResult]:
    """Compare unloaded and synthetic payload shoulder-lift step responses."""
    results: list[JointResult] = []
    shoulder_lift_index = JOINT_NAMES.index("shoulder_lift_joint")
    for payload_mass in (0.0, *PAYLOAD_MASSES_KG):
        model, data, start = build_isolated_ur10e(payload_mass)
        chains_by_robot = build_gravity_compensation_chains(
            model,
            robot_ids=("ur10e",),
        )
        results.extend(
            run_case(
                model,
                data,
                chains_by_robot["ur10e"],
                start,
                case_name=f"payload_{payload_mass:g}kg_shoulder_lift_step",
                payload_mass_kg=payload_mass,
                active_joint_index=shoulder_lift_index,
                target_delta_rad=LOAD_STEP_RAD,
                move_duration_s=0.0,
                settle_time_s=LOAD_SETTLE_TIME_S,
                peak_target_speed_rad_s=0.0,
            )
        )
    return results


def run_fast_trajectory_cases() -> list[JointResult]:
    """Run one fast 0.25 rad trajectory per UR10e joint without payload."""
    results: list[JointResult] = []
    for joint_index, joint_name in enumerate(JOINT_NAMES):
        model, data, start = build_isolated_ur10e(0.0)
        chains_by_robot = build_gravity_compensation_chains(
            model,
            robot_ids=("ur10e",),
        )
        peak_speed = JOINT_SPEED_LIMITS_RAD_S[joint_index] * FAST_SPEED_FRACTION
        move_duration = 1.875 * FAST_DELTA_RAD / peak_speed
        results.extend(
            run_case(
                model,
                data,
                chains_by_robot["ur10e"],
                start,
                case_name=f"fast_{joint_name}_0.25rad_90pct",
                payload_mass_kg=0.0,
                active_joint_index=joint_index,
                target_delta_rad=FAST_DELTA_RAD,
                move_duration_s=move_duration,
                settle_time_s=FAST_SETTLE_TIME_S,
                peak_target_speed_rad_s=peak_speed,
            )
        )
    return results


def write_results(results: list[JointResult]) -> None:
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    with CSV_PATH.open("w", encoding="utf-8", newline="") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=list(results[0]))
        writer.writeheader()
        writer.writerows(results)

    case_names = list(dict.fromkeys(str(row["case"]) for row in results))
    lines = [
        "# UR10e 隔离环境：临界阻尼增益负载与快速轨迹测试",
        "",
        "仅构建 UR10e 机器人；无地面、工作台、工件、夹爪或相机，关闭所有碰撞几何并逐步检查 contact=0。仿真步长为 2 ms，固定使用 `joint_torque_gains.yaml` 中当前临界阻尼增益。",
        "",
        "负载组在 tool0 增加无碰撞的合成 10 cm 立方体惯量，质量为 0/0.5/1.0 kg，局部质心偏置为 Z=0.08 m；各组执行初始目标位姿 shoulder_lift +0.01 rad 并保持 6 s。负载组峰值误差不计 t=0 的目标阶跃跳变量。该合成负载用于响应敏感性比较，不代表实验室工具质量。",
        "",
        "快速轨迹组不加额外负载；六关节分别执行 +0.25 rad 五次静止到静止轨迹，峰值目标速度为对应 UR10e 速度上限的 90%，之后保持 0.5 s。",
        "",
        "| Test case | Payload (kg) | Active joint | Max peak error (rad) | Max final error (rad) | Max actual speed (rad/s) | Target peak speed (rad/s) | Max effort use | Saturated joint-steps | Contacts |",
        "|---|---:|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for case_name in case_names:
        rows = [row for row in results if row["case"] == case_name]
        active = str(rows[0]["active_joint"])
        peak_position_error = max(float(row["peak_error_rad"]) for row in rows)
        final_position_error = max(abs(float(row["final_error_rad"])) for row in rows)
        actual_speed = max(float(row["peak_speed_rad_s"]) for row in rows)
        target_speed = float(rows[0]["target_peak_speed_rad_s"])
        max_effort_fraction = max(float(row["peak_effort_fraction"]) for row in rows)
        saturated_steps = sum(int(row["saturated_steps"]) for row in rows)
        max_contacts = max(int(row["max_contacts"]) for row in rows)
        lines.append(
            f"| {case_name} | {float(rows[0]['payload_mass_kg']):.1f} | {active} "
            f"| {peak_position_error:.6g} | {final_position_error:.6g} "
            f"| {actual_speed:.6g} | {target_speed:.6g} "
            f"| {max_effort_fraction:.1%} | {saturated_steps} | {max_contacts} |"
        )
    lines.extend(
        [
            "",
            "Per-joint metrics, including final velocity, torque peaks, effort limits, and saturated steps, are in the adjacent CSV.",
            "",
            "The critical-damping gains were computed using the zero-pose diagonal inertia approximation; tests start from the confirmed UR10e workcell initial joint pose. These two test categories do not establish stability for all poses, contact forces, or payload geometries.",
            "",
            f"Detailed data: `{CSV_PATH.relative_to(ROOT)}`.",
        ]
    )
    REPORT_PATH.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> None:
    results = run_payload_cases()
    results.extend(run_fast_trajectory_cases())
    write_results(results)
    print(REPORT_PATH)


if __name__ == "__main__":
    main()
