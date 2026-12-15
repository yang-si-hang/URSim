"""Verify locked hand-eye and intrinsic values against the camera scene."""

import hashlib
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
SCENE_PATH = ROOT / "assets/scenes/ur_workcell/scene.yaml"


def verify_camera_extrinsics() -> list[str]:
    """Raise ValueError if source hashes, frame semantics, or scene matrices drift."""
    scene = yaml.safe_load(SCENE_PATH.read_text(encoding="utf-8"))
    entities = {entity["id"]: entity for entity in scene["entities"]}
    verified = []
    specifications = {
        "ur3e_gemini336_sim_camera": ("ur3e_overview_handeye.yaml", "tool0"),
        "ur10e_gemini336_sim_camera": ("ur10e_wrist_handeye.yaml", "flange"),
    }
    for entity_id, (filename, parent_frame) in specifications.items():
        camera = entities[entity_id]
        source = (SCENE_PATH.parent / camera["calibration_source"]).resolve()
        if source.parent != (SCENE_PATH.parent / "calibration").resolve():
            raise ValueError(f"Unexpected calibration source path for {entity_id}")
        digest = hashlib.sha256(source.read_bytes()).hexdigest()
        if digest != camera["calibration_source_sha256"]:
            raise ValueError(f"Calibration SHA-256 mismatch for {entity_id}")
        result = yaml.safe_load(source.read_text(encoding="utf-8"))
        if (
            source.name != filename
            or result.get("transform_name") != "T_TCP_C"
            or result.get("transform_direction") != "camera_to_tcp"
            or result.get("validation_status") != "validated_on_independent_session"
        ):
            raise ValueError(f"Unexpected hand-eye result metadata for {entity_id}")
        if camera["parent_frame"] != parent_frame or camera["child_frame"] != "C":
            raise ValueError(f"Unexpected scene frame convention for {entity_id}")
        source_matrix = np.asarray(result["transform_4x4"], dtype=np.float64)
        scene_pose = camera["mount_pose_on_parent"]
        scene_matrix = np.eye(4)
        scene_matrix[:3, :3] = np.asarray(
            scene_pose["rotation_matrix"], dtype=np.float64
        )
        scene_matrix[:3, 3] = np.asarray(scene_pose["translation_m"], dtype=np.float64)
        if source_matrix.shape != (4, 4) or not np.allclose(
            scene_matrix, source_matrix, atol=1e-12, rtol=0.0
        ):
            raise ValueError(f"Scene extrinsic differs from source for {entity_id}")
        rotation = scene_matrix[:3, :3]
        if not np.allclose(
            rotation.T @ rotation, np.eye(3), atol=1e-9
        ) or not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-9):
            raise ValueError(f"Invalid rotation matrix for {entity_id}")
        intrinsic_path = (SCENE_PATH.parent / camera["intrinsic_source"]).resolve()
        if intrinsic_path.parent != source.parent:
            raise ValueError(f"Unexpected intrinsic source path for {entity_id}")
        intrinsic_bytes = intrinsic_path.read_bytes()
        if (
            hashlib.sha256(intrinsic_bytes).hexdigest()
            != camera["intrinsic_source_sha256"]
        ):
            raise ValueError(f"Intrinsic SHA-256 mismatch for {entity_id}")
        intrinsics = yaml.safe_load(intrinsic_bytes)
        profile = intrinsics["profile"]
        if (
            intrinsics["camera_serial"] != camera["camera_serial"]
            or profile["resolution_px"] != camera["resolution_px"]
            or profile != camera.get("profile", profile)
            or intrinsics["intrinsics_px"] != camera["intrinsics_px"]
            or intrinsics["distortion"] != camera["distortion"]
        ):
            raise ValueError(f"Scene intrinsics differ from source for {entity_id}")
        verified.append(entity_id)
    return verified


def main() -> None:
    verified = verify_camera_extrinsics()
    print(f"Camera calibration integrity: passed ({len(verified)} cameras)")


if __name__ == "__main__":
    main()
