#!/usr/bin/env bash

set -euo pipefail

REPO_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO_ROOT"

uv run --no-sync ruff check . --exclude outputs
uv run --no-sync python -m check.ik_frame_audit
uv run --no-sync python -m check.verify_socket_asset
uv run --no-sync python -m check.verify_camera_extrinsics
uv run --no-sync python -m check.controller_architecture
uv run --no-sync python -m check.recording_architecture
uv run --no-sync python -m check.verify_compiled_mass
uv run --no-sync python -m pytest -q tests/test_ur_torque_control.py -k "compiled_inertia or dual_rnea"
uv run --no-sync python -m pytest -q tests/test_ik_frame_audit.py
uv run --no-sync python -m pytest -q tests/test_quaternion_conversion.py
