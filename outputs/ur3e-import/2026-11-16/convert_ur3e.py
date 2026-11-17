import shutil
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
SOURCE = ROOT / "assets/robots/ur/ur3e/source"
STAGED_PACKAGE = ROOT / "outputs/ur3e-import/2026-11-16/staging/ur_description"
STAGED_URDF = STAGED_PACKAGE / "urdf"
OUTPUT = ROOT / "assets/robots/ur/ur3e/ur3e.urdf"
STAGED_OUTPUT = ROOT / "outputs/ur3e-import/2026-11-16/ur3e.expanded.urdf"


if STAGED_PACKAGE.exists():
    shutil.rmtree(STAGED_PACKAGE)
shutil.copytree(SOURCE / "urdf", STAGED_URDF)
for directory in ("config", "meshes"):
    (STAGED_PACKAGE / directory).symlink_to(
        SOURCE / directory, target_is_directory=True
    )

for path in STAGED_URDF.rglob("*.xacro"):
    source_text = path.read_text()
    source_text = source_text.replace("$(find ur_description)", str(STAGED_PACKAGE))
    source_text = source_text.replace(
        "$(find ${visual_params['mesh']['package']})", str(STAGED_PACKAGE)
    )
    path.write_text(source_text)

subprocess.run(
    [
        str(ROOT / ".venv/bin/xacro"),
        str(STAGED_URDF / "ur.urdf.xacro"),
        "ur_type:=ur3e",
        "name:=ur3e",
        "force_abs_paths:=true",
        "-o",
        str(STAGED_OUTPUT),
    ],
    check=True,
)

expanded = STAGED_OUTPUT.read_text()
expanded = expanded.replace(f"file://{STAGED_PACKAGE}/", "source/")
OUTPUT.write_text(expanded)
STAGED_OUTPUT.write_text(expanded)
