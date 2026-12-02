"""Prepare hand-eye extrinsics for the calibration page's combined write-back."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
import yaml

from .session import content_hash


def prepare_camera_extrinsics_update(
    config_root: str | Path,
    solved_by_arm: dict[str, dict[str, Any]],
    result_files: dict[str, str | Path],
) -> tuple[Path, str]:
    """Return local hand-eye override text after validating both solved results."""
    root = Path(config_root).expanduser().resolve()
    ros = root / "ros"
    profiles_table = yaml.safe_load((ros / "grasp_profiles.yaml").read_text(encoding="utf-8"))
    profiles = profiles_table.get("profiles") if isinstance(profiles_table, dict) else None
    if not isinstance(profiles, dict):
        raise ValueError("grasp_profiles.yaml must contain profiles")

    matching_profiles: dict[str, dict[str, Any]] = {}
    for arm in solved_by_arm:
        matches = [profile for profile in profiles.values()
                   if isinstance(profile, dict) and profile.get("arm") == arm]
        if len(matches) != 1:
            raise ValueError(f"expected exactly one grasp profile for arm {arm}")
        matching_profiles[arm] = matches[0]

    override_path = ros / "camera_extrinsics.local.yaml"
    if override_path.is_file():
        override = yaml.safe_load(override_path.read_text(encoding="utf-8")) or {}
    else:
        override = {}
    if not isinstance(override, dict) or not isinstance(override.get("calibrations", {}), dict):
        raise ValueError("camera_extrinsics.local.yaml must contain mappings")
    calibrations = dict(override.get("calibrations", {}))

    for arm, solved in solved_by_arm.items():
        profile = matching_profiles[arm]
        profile_name = profile.get("calibration")
        result_path = Path(result_files[arm]).expanduser().resolve()
        identity = solved.get("identity", {})
        expected = {
            "arm_id": arm,
            "serial": profile.get("camera_serial"),
            "mount_id": profile.get("mount_id"),
            "camera_id": str(profile.get("camera", "")).removeprefix("camera_"),
            "base_frame": profile.get("base_frame"),
            "flange_frame": profile.get("flange_frame"),
            "optical_frame": profile.get("color_frame"),
        }
        if not isinstance(profile_name, str) or not profile_name:
            raise ValueError(f"grasp profile for arm {arm} has no calibration key")
        if solved.get("schema_version") != 1 or solved.get("arm_id") != arm:
            raise ValueError(f"selected {arm} result is not a single-arm calibration")
        if any(identity.get(key) != value for key, value in expected.items()):
            raise ValueError(f"selected {arm} calibration identity does not match its grasp profile")
        calibration_id = solved.get("calibration_id")
        if calibration_id != content_hash({key: value for key, value in solved.items()
                                           if key != "calibration_id"}):
            raise ValueError(f"selected {arm} calibration content hash is invalid")
        intrinsics = solved.get("intrinsics")
        if not isinstance(intrinsics, dict) or solved.get("intrinsics_sha256") != content_hash(intrinsics):
            raise ValueError(f"selected {arm} calibration intrinsics hash is invalid")
        hand_eye = solved.get("hand_eye", {}).get(arm, {})
        matrix = np.asarray(hand_eye.get("tool_to_camera"), dtype=np.float64)
        if (matrix.shape != (4, 4) or not np.isfinite(matrix).all()
                or not np.allclose(matrix[3], [0.0, 0.0, 0.0, 1.0], atol=1e-8)
                or not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-4)
                or np.linalg.det(matrix[:3, :3]) <= 0.0):
            raise ValueError(f"selected {arm} hand-eye matrix is invalid")
        calibrations[profile_name] = {
            "calibration_id": calibration_id,
            "camera_serial": profile["camera_serial"],
            "mount_id": profile["mount_id"],
            "flange_frame": profile["flange_frame"],
            "color_frame": profile["color_frame"],
            "intrinsics_sha256": solved["intrinsics_sha256"],
            "result_file": str(result_path),
            "T_flange_color": matrix.tolist(),
        }

    override["calibrations"] = calibrations
    document = (
        "# Imported hand-eye results shared by Web evaluation and behavior-tree planning.\n"
        + yaml.safe_dump(override, sort_keys=False)
    )
    return override_path, document
