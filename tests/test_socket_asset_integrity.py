"""Protect the accepted socket asset from unnoticed program or agent edits."""

import hashlib

import pytest

from check.verify_socket_asset import verify_socket_asset


def _write_manifest(directory) -> None:
    lines = []
    for path in sorted(directory.rglob("*")):
        if path.is_file() and path.name != "SHA256SUMS":
            relative = path.relative_to(directory).as_posix()
            lines.append(f"{hashlib.sha256(path.read_bytes()).hexdigest()}  {relative}")
    (directory / "SHA256SUMS").write_text("\n".join(lines) + "\n", encoding="utf-8")


def test_frozen_socket_asset_matches_accepted_manifest() -> None:
    assert len(verify_socket_asset()) >= 10


def test_socket_asset_verifier_rejects_content_and_file_set_drift(tmp_path) -> None:
    (tmp_path / "socket.xml").write_text("accepted", encoding="utf-8")
    _write_manifest(tmp_path)
    assert verify_socket_asset(tmp_path) == ["socket.xml"]

    (tmp_path / "socket.xml").write_text("modified", encoding="utf-8")
    with pytest.raises(ValueError, match="checksum mismatch"):
        verify_socket_asset(tmp_path)

    (tmp_path / "socket.xml").write_text("accepted", encoding="utf-8")
    (tmp_path / "new.obj").write_text("untracked", encoding="utf-8")
    with pytest.raises(ValueError, match="file set changed"):
        verify_socket_asset(tmp_path)
