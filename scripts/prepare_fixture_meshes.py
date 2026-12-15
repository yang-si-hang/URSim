"""Create MotrixSim-compatible copies of the three user-supplied fixture STLs."""

import hashlib
import struct
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIXTURES = (
    (
        Path("assets/objects/fixtures/ur3e_gemini336_base_mount"),
        "gemini_336_base_fixture-v1.STL",
    ),
    (
        Path("assets/objects/fixtures/gemini336_wrist_fixture"),
        "gemini_336_wrist_fixture-v1.STL",
    ),
    (
        Path("assets/objects/fixtures/gemini305_fixture"),
        "gemini_305_fixture-v2.STL",
    ),
)
HEADER = b"URSim binary STL; source header normalized for MotrixSim"


def prepare_mesh(source_path: Path, output_path: Path) -> None:
    source = source_path.read_bytes()
    if len(source) < 84:
        raise ValueError(f"{source_path} is too short to be a binary STL")

    triangle_count = struct.unpack_from("<I", source, 80)[0]
    expected_length = 84 + triangle_count * 50
    if len(source) != expected_length:
        raise ValueError(f"{source_path} has an invalid binary STL length")

    header = HEADER.ljust(80, b"\0")
    prepared = header + source[80:]
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_bytes(prepared)

    if output_path.read_bytes()[80:] != source[80:]:
        raise RuntimeError(f"Triangle data changed while preparing {output_path}")
    print(
        f"{source_path.relative_to(ROOT)} -> {output_path.relative_to(ROOT)} "
        f"triangles={triangle_count} "
        f"source_sha256={hashlib.sha256(source).hexdigest()} "
        f"mesh_data_sha256={hashlib.sha256(source[80:]).hexdigest()}"
    )


def main() -> None:
    for directory, filename in FIXTURES:
        source_path = ROOT / directory / filename
        output_path = ROOT / directory / "motrixsim" / filename
        prepare_mesh(source_path, output_path)


if __name__ == "__main__":
    main()
