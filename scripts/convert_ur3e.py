"""Expand the vendored UR3e Xacro into a MotrixSim-loadable URDF."""

import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "assets/robots/ur/ur3e/source"
DEFAULT_OUTPUT = SOURCE.parent / "ur3e.urdf"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    output = parser.parse_args().output.resolve()

    with TemporaryDirectory(prefix="ursim-ur3e-xacro-") as directory:
        staged_package = Path(directory) / "ur_description"
        staged_urdf = staged_package / "urdf"
        shutil.copytree(SOURCE / "urdf", staged_urdf)
        for name in ("config", "meshes"):
            (staged_package / name).symlink_to(SOURCE / name, target_is_directory=True)

        for path in staged_urdf.rglob("*.xacro"):
            source_text = path.read_text()
            source_text = source_text.replace(
                "$(find ur_description)", str(staged_package)
            )
            source_text = source_text.replace(
                "$(find ${visual_params['mesh']['package']})", str(staged_package)
            )
            path.write_text(source_text)

        expanded_path = Path(directory) / "ur3e.expanded.urdf"
        subprocess.run(
            [
                str(Path(sys.executable).with_name("xacro")),
                str(staged_urdf / "ur.urdf.xacro"),
                "ur_type:=ur3e",
                "name:=ur3e",
                "force_abs_paths:=true",
                "-o",
                str(expanded_path),
            ],
            check=True,
        )
        relative_source = Path(os.path.relpath(SOURCE, output.parent)).as_posix()
        expanded = expanded_path.read_text().replace(
            f"file://{staged_package}/", f"{relative_source}/"
        )
        expanded = expanded.replace(f"{staged_package}/", f"{relative_source}/")

    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(expanded)


if __name__ == "__main__":
    main()
