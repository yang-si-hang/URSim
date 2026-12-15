"""Check the shared UR control boundary and task TCP bindings."""

import ast
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ENTRYPOINT_FUNCTIONS = {
    "scripts/control_ur10e.py": {"main"},
    "scripts/record_dataset.py": {"record_episode", "record_episode.run_episode"},
    "scripts/validate_ur_contact_wrench.py": {"validate"},
    "tasks/turn_light_switch/env_server.py": {
        "URSwitchEnv._build_episode",
        "URSwitchEnv._step_controlled",
    },
}
RUNTIME_ENTRIES = tuple(ROOT / name for name in ENTRYPOINT_FUNCTIONS)
FACTORY = "create_ur_controllers"
WORKCELL_STEP = "step_ur_workcell"
WORKCELL_STEPPER = "URWorkcellStepper"
LEGACY = {
    "apply_gravity_compensated_pd",
    "compute_gravity_compensated_pd_torques",
    "apply_ur_computed_torque",
    "create_ur_computed_torque_controllers",
}
TRACKED_CALLS = LEGACY | {
    "set_joint_torques",
    "URComputedTorque",
    "URController",
    "raw_step",
    "controller_step",
    "controller_torques",
}
# Counts are per function and call category. Each exception is tied to its purpose.
CALL_ALLOWANCES: dict[str, dict[str, dict[str, int]]] = {
    "scripts/audit_ur_dynamics_model.py": {
        "check_ur10e_position_target_response.run_case": {
            "apply_gravity_compensated_pd": 2,
            "raw_step": 1,
        },
    },
    "scripts/compute_inverse_dynamics_trajectory.py": {
        "main": {"controller_torques": 1},
    },
    "scripts/control_ur10e.py": {
        "apply_gravity_compensated_pd": {
            "compute_gravity_compensated_pd_torques": 1,
            "set_joint_torques": 1,
        },
    },
    "scripts/evaluate_ur10e_torque_dynamics.py": {
        "run_speed_profile": {"apply_gravity_compensated_pd": 1, "raw_step": 1},
    },
    "scripts/evaluate_ur3e_critical_damping_gains.py": {
        "run_test": {"apply_gravity_compensated_pd": 1, "raw_step": 1},
    },
    "scripts/evaluate_ur3e_gain_sensitivity.py": {
        "run_case": {"apply_gravity_compensated_pd": 1, "raw_step": 1},
    },
    "scripts/inverse_dynamics.py": {
        "create_ur_computed_torque_controllers": {"URComputedTorque": 1},
        "apply_ur_computed_torque": {"controller_torques": 1, "set_joint_torques": 1},
    },
    "scripts/ur_controller.py": {
        "URController.__init__": {"URComputedTorque": 1},
        "URController.step": {"controller_torques": 1, "set_joint_torques": 1},
        "create_ur_controllers": {"URController": 1},
        "URWorkcellStepper.step_ur_workcell": {"controller_step": 2, "raw_step": 1},
    },
    "scripts/validate_robotiq_position_dynamics.py": {
        "run": {"raw_step": 1},
    },
    "scripts/validate_ur10e_critical_damping_load_fast.py": {
        "run_case": {"apply_gravity_compensated_pd": 1, "raw_step": 1},
    },
    "scripts/validate_ur3e_critical_damped_operating_range.py": {
        "run_synchronous_multijoint_case": {
            "apply_gravity_compensated_pd": 1,
            "raw_step": 1,
        },
        "run_trajectory_case": {"apply_gravity_compensated_pd": 1, "raw_step": 1},
        "run_workcell_contact_case": {"apply_gravity_compensated_pd": 1, "raw_step": 1},
    },
    "scripts/validate_ur3e_critical_damping_gains.py": {
        "run_case": {"apply_gravity_compensated_pd": 1, "raw_step": 1},
    },
    "scripts/validate_ur3e_extended_motion_contact.py": {
        "motion_case": {"apply_gravity_compensated_pd": 1, "raw_step": 1},
        "run_controlled_contact": {"apply_gravity_compensated_pd": 1, "raw_step": 1},
        "run_workcell_contact_repeats": {
            "apply_gravity_compensated_pd": 2,
            "raw_step": 1,
        },
    },
    "scripts/validate_ur3e_long_hold_payload_range.py": {
        "run_long_holds": {"apply_gravity_compensated_pd": 1, "raw_step": 1},
        "run_saturation_recovery": {"apply_gravity_compensated_pd": 1, "raw_step": 1},
    },
    "scripts/validate_ur_final_gains_cycle.py": {
        "run_robot": {"apply_gravity_compensated_pd": 1, "raw_step": 1},
    },
    "scripts/validate_ur_torque_remaining.py": {
        "run_isolated": {"apply_gravity_compensated_pd": 1, "raw_step": 1},
        "run_ur10e_mapping": {"apply_gravity_compensated_pd": 1, "raw_step": 1},
        "run_workcell_contact": {"apply_gravity_compensated_pd": 2, "raw_step": 1},
        "run_zero_torque": {
            "apply_gravity_compensated_pd": 1,
            "raw_step": 1,
            "set_joint_torques": 1,
        },
    },
    "tasks/turn_light_switch/env_server.py": {
        "_closed_gripper_joint_positions": {"raw_step": 1},
    },
}


def _symbol(expression: ast.expr, bindings: dict[str, str]) -> str:
    if isinstance(expression, ast.Name):
        return bindings.get(expression.id, expression.id)
    if isinstance(expression, ast.Attribute):
        if expression.attr == "step":
            return (
                "raw_step"
                if _symbol(expression.value, bindings) == "motrixsim"
                else "controller_step"
            )
        if expression.attr == "torques":
            return "controller_torques"
        return expression.attr
    return ""


def _call_sites(tree: ast.Module) -> list[tuple[str, str, int]]:
    """Resolve direct calls and aliases, keeping qualified function and line."""
    bindings = {"mx": "motrixsim"}
    assignments: list[tuple[str, ast.expr]] = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                if alias.name == "motrixsim":
                    bindings[alias.asname or alias.name] = "motrixsim"
        elif isinstance(node, ast.ImportFrom):
            for alias in node.names:
                kind = (
                    "raw_step"
                    if node.module == "motrixsim" and alias.name == "step"
                    else alias.name
                )
                bindings[alias.asname or alias.name] = kind
        elif isinstance(node, ast.Assign):
            assignments.extend(
                (target.id, node.value)
                for target in node.targets
                if isinstance(target, ast.Name)
            )
        elif (
            isinstance(node, ast.AnnAssign)
            and isinstance(node.target, ast.Name)
            and node.value is not None
        ):
            assignments.append((node.target.id, node.value))

    tracked = TRACKED_CALLS | {"motrixsim", FACTORY, WORKCELL_STEP, WORKCELL_STEPPER}
    while True:
        previous_size = len(bindings)
        for name, value in assignments:
            kind = _symbol(value, bindings)
            if kind in tracked:
                bindings.setdefault(name, kind)
        if len(bindings) == previous_size:
            break

    sites: list[tuple[str, str, int]] = []

    def visit(node: ast.AST, owner: str = "") -> None:
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            owner = f"{owner}.{node.name}" if owner else node.name
        if isinstance(node, ast.Call):
            sites.append(
                (owner or "<module>", _symbol(node.func, bindings), node.lineno)
            )
        for child in ast.iter_child_nodes(node):
            visit(child, owner)

    visit(tree)
    return sites


def violations(source: str, filename: str = "<source>") -> list[str]:
    """Return runtime boundary and unapproved direct call diagnostics."""
    tree = ast.parse(source, filename=filename)
    relative = Path(filename).as_posix()
    sites = _call_sites(tree)
    allowed = CALL_ALLOWANCES.get(relative, {})
    counts: Counter[tuple[str, str]] = Counter()
    issues: list[str] = []
    for owner, kind, line in sites:
        if kind not in TRACKED_CALLS:
            continue
        counts[owner, kind] += 1
        if counts[owner, kind] <= allowed.get(owner, {}).get(kind, 0):
            continue
        if kind == "raw_step":
            reason = f"raw physics step bypasses {WORKCELL_STEP}"
        elif kind in LEGACY:
            reason = f"forbidden legacy controller call: {kind}"
        else:
            reason = f"direct controller bypass call: {kind}"
        issues.append(f"{line}: {owner}: {reason}")
    for owner, expected in allowed.items():
        for kind, count in expected.items():
            if counts[owner, kind] < count:
                issues.append(
                    f"{owner}: inventory expected {count} {kind} call(s), found {counts[owner, kind]}"
                )

    entrypoints = ENTRYPOINT_FUNCTIONS.get(relative)
    if entrypoints is not None or filename == "<source>":
        required = {
            kind
            for owner, kind, _ in sites
            if entrypoints is None or owner in entrypoints
        }
        if FACTORY not in required:
            issues.append(f"missing shared controller factory `{FACTORY}`")
        if WORKCELL_STEP not in required:
            issues.append(f"missing shared workcell step entrypoint `{WORKCELL_STEP}`")
        if WORKCELL_STEPPER not in required:
            issues.append(f"missing bound workcell stepper `{WORKCELL_STEPPER}`")
    for node in ast.walk(tree):
        if entrypoints is not None and (
            isinstance(node, ast.Import)
            and any(alias.name == "scripts.inverse_dynamics" for alias in node.names)
            or isinstance(node, ast.ImportFrom)
            and node.module == "scripts.inverse_dynamics"
        ):
            issues.append(
                f"{node.lineno}: inverse_dynamics bypasses named shared calls"
            )
        if (
            isinstance(node, ast.ImportFrom)
            and node.module
            in {
                "motrixsim",
                "scripts.ur_controller",
                "scripts.control_ur10e",
                "scripts.inverse_dynamics",
            }
            and any(alias.name == "*" for alias in node.names)
        ):
            issues.append(f"{node.lineno}: wildcard import obscures control calls")
    return issues


def check_task_tcp_bindings() -> None:
    """Audit task Python sources and enforce the confirmed UR10e TCP convention."""
    failures = []
    for path in sorted((ROOT / "tasks").rglob("*.py")):
        relative_path = path.relative_to(ROOT)
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(relative_path))
        for node in ast.walk(tree):
            if isinstance(node, ast.Constant) and isinstance(node.value, str):
                frame = node.value
                if frame.split("_")[-1] in {"tool0", "flange"}:
                    print(f"Task TCP candidate: {relative_path}:{node.lineno}: {frame}")
                if frame in {"ur10e_tool0", "ur10e.tool0"}:
                    failures.append(
                        f"{relative_path}:{node.lineno}: use UR10e flange for TCP"
                    )
            if relative_path.parts[1] != "turn_light_switch":
                continue
            if (
                isinstance(node, ast.Assign)
                and any(
                    isinstance(target, ast.Name) and target.id == "TCP_LINK"
                    for target in node.targets
                )
                and (
                    not isinstance(node.value, ast.Constant)
                    or node.value.value != "ur10e_flange"
                )
            ):
                failures.append(
                    f"{relative_path}:{node.lineno}: TCP_LINK must be ur10e_flange"
                )
            if not isinstance(node, ast.Call):
                continue
            if isinstance(node.func, ast.Name) and node.func.id == "plan_move":
                keyword = "tcp_link"
            elif isinstance(node.func, ast.Attribute) and node.func.attr == "IkChain":
                keyword = "end_link"
            else:
                continue
            if not any(
                argument.arg == keyword
                and isinstance(argument.value, ast.Name)
                and argument.value.id == "TCP_LINK"
                for argument in node.keywords
            ):
                failures.append(
                    f"{relative_path}:{node.lineno}: pass {keyword}=TCP_LINK explicitly"
                )
    if failures:
        raise SystemExit("Task TCP binding violations:\n- " + "\n- ".join(failures))
    print("Task TCP bindings: passed")


def main() -> None:
    sources = sorted(
        path
        for folder in ("scripts", "tasks", "check")
        for path in (ROOT / folder).rglob("*.py")
    )
    failures = [
        f"{path.relative_to(ROOT)}:{issue}"
        for path in sources
        for issue in violations(
            path.read_text(encoding="utf-8"), path.relative_to(ROOT).as_posix()
        )
    ]
    if failures:
        raise SystemExit(
            "UR controller architecture violations:\n- " + "\n- ".join(failures)
        )
    print(f"UR controller architecture: passed ({len(sources)} source files)")
    check_task_tcp_bindings()


if __name__ == "__main__":
    main()
