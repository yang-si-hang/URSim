"""Validate and report the composed turn-light-switch task scene."""

import argparse
import json
import sys
from pathlib import Path

from tasks.turn_light_switch.scene_manifest import (
    effective_scene_report,
    write_effective_scene_report,
)


def main() -> int:
    """Validate scene composition and optionally save its source report."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--report",
        type=Path,
        help="write the effective entity list and source hashes to this JSON path",
    )
    args = parser.parse_args()
    try:
        report = effective_scene_report()
        if args.report is not None:
            write_effective_scene_report(args.report)
    except (FileNotFoundError, TypeError, ValueError) as error:
        print(f"Scene validation failed: {error}", file=sys.stderr)
        return 1

    print(json.dumps(report, indent=2, sort_keys=True))
    if args.report is not None:
        print(f"Saved effective scene report: {args.report.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
