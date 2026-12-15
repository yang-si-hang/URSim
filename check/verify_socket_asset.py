"""Verify the accepted light-switch asset against its immutable hash manifest."""

from __future__ import annotations

import hashlib
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOCKET_DIRECTORY = ROOT / "assets/objects/socket"
MANIFEST_NAME = "SHA256SUMS"
HASH_PATTERN = re.compile(r"^[0-9a-f]{64}$")


def verify_socket_asset(asset_directory: Path = SOCKET_DIRECTORY) -> list[str]:
    """Raise ValueError on any content or file-set drift; return verified files."""
    directory = asset_directory.resolve()
    manifest_path = directory / MANIFEST_NAME
    if not manifest_path.is_file():
        raise ValueError(f"Missing frozen socket asset manifest: {manifest_path}")

    expected: dict[str, str] = {}
    for line_number, line in enumerate(
        manifest_path.read_text(encoding="utf-8").splitlines(), start=1
    ):
        if not line.strip():
            continue
        parts = line.split(maxsplit=1)
        if len(parts) != 2 or not HASH_PATTERN.fullmatch(parts[0]):
            raise ValueError(f"Invalid socket hash manifest line {line_number}")
        relative = parts[1].removeprefix("*")
        relative_path = Path(relative)
        if relative_path.is_absolute() or ".." in relative_path.parts:
            raise ValueError(f"Unsafe socket manifest path on line {line_number}")
        normalized = relative_path.as_posix()
        if normalized == MANIFEST_NAME or normalized in expected:
            raise ValueError(f"Duplicate or recursive socket manifest path: {relative}")
        expected[normalized] = parts[0]

    actual_paths = {
        path.relative_to(directory).as_posix()
        for path in directory.rglob("*")
        if path.is_file() and path != manifest_path
    }
    if actual_paths != set(expected):
        missing = sorted(set(expected) - actual_paths)
        untracked = sorted(actual_paths - set(expected))
        raise ValueError(
            f"Frozen socket file set changed; missing={missing}, untracked={untracked}"
        )

    mismatches = []
    for relative in sorted(expected):
        digest = hashlib.sha256((directory / relative).read_bytes()).hexdigest()
        if digest != expected[relative]:
            mismatches.append(relative)
    if mismatches:
        raise ValueError(f"Frozen socket asset checksum mismatch: {mismatches}")
    return sorted(expected)


def main() -> None:
    verified = verify_socket_asset()
    print(f"Frozen socket asset integrity: passed ({len(verified)} files)")


if __name__ == "__main__":
    main()
