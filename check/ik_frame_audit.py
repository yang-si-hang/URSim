"""Audit production inverse-kinematics solver coordinate flows."""

import argparse
import ast
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOLVERS = frozenset({"DlsSolver", "GaussNewtonSolver"})
EXPECTED_SOLVERS = {
    "scripts/ur_controller.py": "DlsSolver",
    "scripts/plan_cartesian_trajectory.py": "DlsSolver",
    "tasks/turn_light_switch/env_server.py": "DlsSolver",
}


@dataclass(frozen=True)
class SolverSite:
    path: str
    line: int
    solver: str


def _attribute_path(node: ast.expr) -> tuple[str, ...]:
    if isinstance(node, ast.Name):
        return (node.id,)
    if isinstance(node, ast.Attribute):
        return (*_attribute_path(node.value), node.attr)
    return ()


def _solver_sites(
    source: str, filename: str
) -> tuple[list[SolverSite], list[SolverSite], int]:
    tree = ast.parse(source, filename=filename)
    solver_aliases: dict[str, str] = {}
    module_aliases: set[str] = {"motrixsim"}
    ik_module_aliases: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                if alias.name == "motrixsim":
                    module_aliases.add(alias.asname or "motrixsim")
                if alias.name == "motrixsim.ik":
                    ik_module_aliases.add(alias.asname or "ik")
        elif isinstance(node, ast.ImportFrom):
            if node.module == "motrixsim.ik":
                for alias in node.names:
                    if alias.name in SOLVERS:
                        solver_aliases[alias.asname or alias.name] = alias.name
            elif node.module == "motrixsim":
                for alias in node.names:
                    if alias.name == "ik":
                        ik_module_aliases.add(alias.asname or alias.name)
        elif isinstance(node, (ast.Assign, ast.AnnAssign)):
            value = node.value
            targets = node.targets if isinstance(node, ast.Assign) else [node.target]
            path = _attribute_path(value) if value is not None else ()
            resolved = next((name for name in SOLVERS if path[-1:] == (name,)), None)
            if resolved is None and isinstance(value, ast.Name):
                resolved = solver_aliases.get(value.id)
            if resolved is None and len(path) >= 3:
                if path[-3] in module_aliases and path[-2:] == ("ik", path[-1]):
                    resolved = path[-1] if path[-1] in SOLVERS else None
                elif path[-2] in ik_module_aliases and path[-1] in SOLVERS:
                    resolved = path[-1]
            if resolved is not None:
                for target in targets:
                    if isinstance(target, ast.Name):
                        solver_aliases[target.id] = resolved

    def constructor(call: ast.Call) -> str | None:
        path = _attribute_path(call.func)
        if isinstance(call.func, ast.Name):
            return solver_aliases.get(call.func.id)
        if not path or path[-1] not in SOLVERS:
            return None
        if len(path) >= 3 and path[-3] in module_aliases and path[-2] == "ik":
            return path[-1]
        if len(path) >= 2 and path[-2] in ik_module_aliases:
            return path[-1]
        return None

    nodes = tuple(ast.walk(tree))
    constructors = [
        SolverSite(filename, node.lineno, name)
        for node in nodes
        if isinstance(node, ast.Call) and (name := constructor(node)) is not None
    ]
    instances: dict[tuple[str, ...], str] = {}
    assignments = [
        node for node in nodes if isinstance(node, (ast.Assign, ast.AnnAssign))
    ]
    for node in sorted(assignments, key=lambda assignment: assignment.lineno):
        value = node.value
        if value is None:
            continue
        solver = (
            constructor(value)
            if isinstance(value, ast.Call)
            else instances.get(_attribute_path(value))
        )
        if solver is None:
            continue
        targets = node.targets if isinstance(node, ast.Assign) else [node.target]
        for target in targets:
            if path := _attribute_path(target):
                instances[path] = solver

    solves = []
    for node in nodes:
        if not (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Attribute)
            and node.func.attr == "solve"
        ):
            continue
        receiver = node.func.value
        solver = (
            constructor(receiver)
            if isinstance(receiver, ast.Call)
            else instances.get(_attribute_path(receiver))
        )
        if solver is not None:
            solves.append(SolverSite(filename, node.lineno, solver))
    chain_calls = sum(
        isinstance(node, ast.Call) and _attribute_path(node.func)[-1:] == ("IkChain",)
        for node in nodes
    )
    return (
        sorted(constructors, key=lambda site: site.line),
        sorted(solves, key=lambda site: site.line),
        chain_calls,
    )


def inventory() -> tuple[list[SolverSite], list[SolverSite], int, list[str]]:
    constructors: list[SolverSite] = []
    solves: list[SolverSite] = []
    chain_only_files: list[str] = []
    chain_calls_total = 0
    for directory in (ROOT / "scripts", ROOT / "tasks"):
        for path in sorted(directory.rglob("*.py")):
            relative = path.relative_to(ROOT).as_posix()
            source = path.read_text(encoding="utf-8")
            found, calls, chains = _solver_sites(source, relative)
            constructors.extend(found)
            solves.extend(calls)
            chain_calls_total += chains
            if chains and not found:
                chain_only_files.append(relative)
    return constructors, solves, chain_calls_total, chain_only_files


def _function(
    tree: ast.Module, name: str
) -> ast.FunctionDef | ast.AsyncFunctionDef | None:
    return next(
        (
            node
            for node in ast.walk(tree)
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
            and node.name == name
        ),
        None,
    )


def _flow_issues() -> list[str]:
    issues: list[str] = []
    controller = ast.parse((ROOT / "scripts/ur_controller.py").read_text())
    planner = ast.parse((ROOT / "scripts/plan_cartesian_trajectory.py").read_text())
    switch = ast.parse((ROOT / "tasks/turn_light_switch/env_server.py").read_text())
    controller_method = _function(controller, "to_joint_reference")
    planner_method = _function(planner, "plan_move")
    switch_method = _function(switch, "_set_switch_approach_pose")
    switch_caller = _function(switch, "_execute_target")

    def source(node: ast.AST | None) -> str:
        return "" if node is None else ast.unparse(node)

    controller_text = source(controller_method)
    if not all(
        marker in controller_text
        for marker in (
            "self.base_position_world + self.base_rotation_world @ target",
            "quaternion_world",
            "self.solver.solve(self.chain, self.scratch, target_pose)",
        )
    ):
        issues.append(
            "controller explicit-base position/orientation-to-world flow changed"
        )
    controller_module = (ROOT / "scripts/ur_controller.py").read_text()
    if (
        "tcp_link is not None and cartesian_base_pose_world is None"
        not in controller_module
    ):
        issues.append("Cartesian controller does not reject a missing formal base")
    if "if base_pose_world is None:" not in controller_module:
        issues.append("Cartesian adapter has an implicit-base fallback")
    planner_text = source(planner_method)
    if not all(
        marker in planner_text
        for marker in (
            "base_pose_world: Sequence[float]",
            "np.linalg.inv(formal_base_world) @ _pose_matrix_xyzw(tcp_world)",
            "pose[:3] = start_pose[:3] + fraction * delta",
            "formal_base_world @ _pose_matrix_xyzw(pose)",
            "solver.solve(chain, data, pose_world)",
            "'frame': 'base'",
            "'schema': 'ursim.cartesian_trajectory.v2'",
        )
    ):
        issues.append(
            "plan_move formal-base pose, solve boundary or output flow changed"
        )
    if planner_text.count("formal_base_world @ _pose_matrix_xyzw(pose)") != 1:
        issues.append(
            "plan_move must transform each full formal-base pose to world once"
        )
    switch_text = source(switch_method)
    if not all(
        marker in switch_text
        for marker in (
            "pose_xyzw(self._base_pose_world() @ pose_matrix(target_base))",
            "start_link=BASE_LINK",
            "solver.solve(chain, self.data, target_world)",
        )
    ):
        issues.append("switch preset formal-base-to-world solver flow changed")
    switch_module = (ROOT / "tasks/turn_light_switch/env_server.py").read_text()
    if (
        "resolve_controller_base_pose_world(ROBOT_ID)" not in switch_module
        or "self._formal_base_pose_world = pose_matrix(" not in switch_module
    ):
        issues.append("switch task does not cache the shared formal scene base")
    caller_text = source(switch_caller)
    if not all(
        marker in caller_text
        for marker in (
            "delta_base = target_base[:3] - current_base[:3]",
            "target_orientation_xyzw=tuple((float(value) for value in target_base[3:]))",
            "base_pose_world=tuple((float(value) for value in pose_xyzw(base_pose_world)))",
            "plan_move(self.model, plan_data",
        )
    ):
        issues.append(
            "switch trajectory caller must plan in formal base and pass its explicit pose"
        )
    planner_module = (ROOT / "scripts/plan_cartesian_trajectory.py").read_text()
    if 'resolve_controller_base_pose_world("ur10e")' not in planner_module:
        issues.append("planner CLI does not bind the shared formal scene base")
    resolver_module = (ROOT / "scripts/view_ur_workcell_preview.py").read_text()
    resolver = ast.parse(resolver_module)
    resolver_text = source(_function(resolver, "resolve_controller_base_pose_world"))
    if not all(
        marker in resolver_text
        for marker in (
            "robot_controller_base_pose_on_table(robot)",
            "rotate_vector_xyzw(table_rotation, base_position_table)",
            "quaternion_multiply_xyzw(table_rotation, base_rotation_table)",
        )
    ):
        issues.append("shared formal-base resolver composition changed")
    contact_verifier = (ROOT / "scripts/validate_ur_contact_wrench.py").read_text()
    if 'resolve_controller_base_pose_world("ur10e")' not in contact_verifier:
        issues.append("contact verifier does not use the shared formal scene base")
    return issues


def audit() -> tuple[list[str], list[SolverSite], int, list[str]]:
    sites, solves, chain_calls, chain_only_files = inventory()
    issues: list[str] = []
    actual = {site.path: site.solver for site in sites}
    duplicates = sorted(
        path for path in actual if sum(site.path == path for site in sites) > 1
    )
    if duplicates:
        issues.append(
            "multiple solver constructors in reviewed source file(s): "
            + ", ".join(duplicates)
        )
    if actual != EXPECTED_SOLVERS:
        added = sorted(actual.keys() - EXPECTED_SOLVERS.keys())
        removed = sorted(EXPECTED_SOLVERS.keys() - actual.keys())
        changed = sorted(
            path
            for path in actual.keys() & EXPECTED_SOLVERS.keys()
            if actual[path] != EXPECTED_SOLVERS[path]
        )
        if added:
            issues.append(f"unreviewed solver entry point(s): {', '.join(added)}")
        if removed:
            issues.append(
                f"reviewed solver entry point(s) removed: {', '.join(removed)}"
            )
        if changed:
            issues.append(f"solver type changed at: {', '.join(changed)}")
    for path, solver in EXPECTED_SOLVERS.items():
        calls = [site for site in solves if site.path == path]
        if len(calls) != 1 or calls[0].solver != solver:
            lines = ", ".join(str(site.line) for site in calls) or "none"
            issues.append(
                f"{path}: expected one reviewed {solver}.solve() call; found lines {lines}"
            )
    issues.extend(_flow_issues())
    return issues, solves, chain_calls, chain_only_files


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    issues, sites, chain_calls, chain_only_files = audit()
    print("IK solver inventory:")
    for site in sites:
        print(f"  {site.path}:{site.line}: {site.solver}.solve()")
    print("Solver boundary: DLS and Gauss-Newton targets are world-frame poses.")
    print(
        f"IkChain inventory: {chain_calls} total constructor call(s); "
        f"{len(chain_only_files)} source file(s) use chains without a solver."
    )
    if issues:
        print("IK frame audit findings:")
        for issue in issues:
            print(f"  - {issue}")
        return 1
    print("IK frame audit: passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
