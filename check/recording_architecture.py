"""Enforce the shared MCAP recording API and required configuration boundary."""

import ast
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PUBLIC_MODULE = "scripts/record_dataset.py"
PUBLIC_WRITER_FACTORY = "open_mcap_episode"
INTERNAL_WRITER_NAMES = {"McapEpisodeWriter", "_McapEpisodeWriter"}


def _imports_mcap(node: ast.AST) -> bool:
    if isinstance(node, ast.ImportFrom):
        modules = (node.module or "",)
    elif isinstance(node, ast.Import):
        modules = tuple(alias.name for alias in node.names)
    else:
        return False
    return any(module == "mcap" or module.startswith("mcap.") for module in modules)


def _imports_internal_writer(tree: ast.AST) -> bool:
    for node in ast.walk(tree):
        if (
            isinstance(node, ast.ImportFrom)
            and node.module == "scripts.record_dataset"
            and any(
                alias.name in INTERNAL_WRITER_NAMES or alias.name == "*"
                for alias in node.names
            )
        ):
            return True
        if (
            isinstance(node, ast.Import)
            and any(alias.name == "scripts.record_dataset" for alias in node.names)
            and any(
                isinstance(child, ast.Attribute) and child.attr in INTERNAL_WRITER_NAMES
                for child in ast.walk(tree)
            )
        ):
            return True
        if isinstance(node, ast.ClassDef) and node.name in INTERNAL_WRITER_NAMES:
            return True
    return False


def module_violations(source: str, filename: str) -> list[str]:
    """Require all MCAP output to use the shared episode writer interface."""
    tree = ast.parse(source, filename=filename)
    relative_path = Path(filename).as_posix()
    issues: list[str] = []
    for node in ast.walk(tree):
        if (
            isinstance(node, (ast.Import, ast.ImportFrom))
            and _imports_mcap(node)
            and relative_path != PUBLIC_MODULE
        ):
            issues.append("only scripts/record_dataset.py may import MCAP")
            break
    if relative_path != PUBLIC_MODULE and _imports_internal_writer(tree):
        issues.append(
            f"use {PUBLIC_WRITER_FACTORY} instead of the internal MCAP writer"
        )
    if relative_path == PUBLIC_MODULE and not any(
        isinstance(node, ast.FunctionDef) and node.name == PUBLIC_WRITER_FACTORY
        for node in tree.body
    ):
        issues.append(f"missing public {PUBLIC_WRITER_FACTORY}(final_path) API")
    return issues


def public_api_violations(source: str) -> list[str]:
    """Check that both Python and CLI entrypoints require validated config."""
    tree = ast.parse(source, filename=PUBLIC_MODULE)
    issues: list[str] = []
    record_episode = next(
        (
            node
            for node in tree.body
            if isinstance(node, ast.FunctionDef) and node.name == "record_episode"
        ),
        None,
    )
    if record_episode is None:
        return ["missing public record_episode(config_path) API"]
    args = record_episode.args
    positional_defaults = [None] * (len(args.args) - len(args.defaults)) + list(
        args.defaults
    )
    config_index = next(
        (
            index
            for index, argument in enumerate(args.args)
            if argument.arg == "config_path"
        ),
        None,
    )
    if config_index is None or positional_defaults[config_index] is not None:
        issues.append("record_episode must require config_path with no default")

    calls = sorted(
        (call for call in ast.walk(record_episode) if isinstance(call, ast.Call)),
        key=lambda call: call.lineno,
    )
    call_names = [
        call.func.id
        if isinstance(call.func, ast.Name)
        else call.func.attr
        if isinstance(call.func, ast.Attribute)
        else ""
        for call in calls
    ]
    if "parse_config" not in call_names:
        issues.append("record_episode must load and validate config")
    else:
        config_line = min(
            call.lineno
            for call, call_name in zip(calls, call_names, strict=True)
            if call_name == "parse_config"
        )
        for boundary in (
            "build_workcell",
            "build_turn_light_switch_scene",
            "RenderApp",
            PUBLIC_WRITER_FACTORY,
            "output_path",
        ):
            later_calls = [
                call.lineno
                for call, call_name in zip(calls, call_names, strict=True)
                if call_name == boundary
            ]
            if later_calls and config_line > min(later_calls):
                issues.append(f"config validation must precede {boundary}")

    main = next(
        (
            node
            for node in tree.body
            if isinstance(node, ast.FunctionDef) and node.name == "main"
        ),
        None,
    )
    if main is None:
        issues.append("missing CLI main()")
    else:
        required_config = False
        calls_record_api = False
        for node in ast.walk(main):
            if not isinstance(node, ast.Call):
                continue
            if (
                isinstance(node.func, ast.Attribute)
                and node.func.attr == "add_argument"
                and node.args
                and isinstance(node.args[0], ast.Constant)
                and node.args[0].value == "--config"
            ):
                required_config = any(
                    keyword.arg == "required"
                    and isinstance(keyword.value, ast.Constant)
                    and keyword.value.value is True
                    for keyword in node.keywords
                )
            if isinstance(node.func, ast.Name) and node.func.id == "record_episode":
                calls_record_api = (
                    bool(node.args)
                    and isinstance(node.args[0], ast.Attribute)
                    and node.args[0].attr == "config"
                )
        if not required_config:
            issues.append("CLI --config must be required")
        if not calls_record_api:
            issues.append("CLI must pass --config to record_episode")
    return issues


def check_repository() -> None:
    failures: list[str] = []
    for root_name in ("scripts", "tasks"):
        for path in sorted((ROOT / root_name).rglob("*.py")):
            relative_path = path.relative_to(ROOT).as_posix()
            failures.extend(
                f"{relative_path}: {issue}"
                for issue in module_violations(
                    path.read_text(encoding="utf-8"), relative_path
                )
            )
    public_source = (ROOT / PUBLIC_MODULE).read_text(encoding="utf-8")
    failures.extend(public_api_violations(public_source))
    if failures:
        raise SystemExit(
            "Recording architecture violations:\n- " + "\n- ".join(failures)
        )
    print("Recording architecture: passed")


if __name__ == "__main__":
    check_repository()
