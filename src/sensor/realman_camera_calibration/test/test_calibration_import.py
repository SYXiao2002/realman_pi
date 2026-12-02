import shutil
from pathlib import Path

import numpy as np
import pytest
import yaml

from realman_camera_calibration.atomic_config import write_config_files
from realman_camera_calibration.calibration_import import prepare_camera_extrinsics_update
from realman_camera_calibration.session import content_hash, session_identity


ROOT = Path(__file__).parents[4]


def solved_result(config, arm, *, calibration_id_suffix=""):
    intrinsics = {"k": [100.0, 0.0, 50.0, 0.0, 100.0, 50.0, 0.0, 0.0, 1.0]}
    matrix = np.eye(4)
    matrix[0, 3] = 0.1 if arm == "l" else 0.2
    result = {
        "schema_version": 1,
        "session_id": f"session-{arm}-calibration",
        "arm_id": arm,
        "identity": session_identity(config, arm),
        "intrinsics": intrinsics,
        "intrinsics_sha256": content_hash(intrinsics),
        "hand_eye": {arm: {"tool_to_camera": matrix.tolist()}},
    }
    result["calibration_id"] = content_hash(result) + calibration_id_suffix
    return result


def test_prepare_camera_extrinsics_imports_both_arms_and_preserves_other_keys(tmp_path):
    ros = tmp_path / "ros"
    ros.mkdir()
    shutil.copy2(ROOT / "config/ros/grasp_profiles.yaml", ros / "grasp_profiles.yaml")
    (ros / "camera_extrinsics.local.yaml").write_text(
        "calibrations:\n  archived: {calibration_id: keep-me}\n", encoding="utf-8"
    )
    camera_config = yaml.safe_load((ROOT / "config/ros/camera_calibration.yaml").read_text())
    left, right = solved_result(camera_config, "l"), solved_result(camera_config, "r")
    left_path, right_path = tmp_path / "left.json", tmp_path / "right.json"
    left_path.write_text("{}", encoding="utf-8")
    right_path.write_text("{}", encoding="utf-8")

    path, text = prepare_camera_extrinsics_update(
        tmp_path, {"l": left, "r": right}, {"l": left_path, "r": right_path}
    )
    document = yaml.safe_load(text)

    assert path == ros / "camera_extrinsics.local.yaml"
    assert document["calibrations"]["left_wrist"]["calibration_id"] == left["calibration_id"]
    assert document["calibrations"]["right_wrist"]["calibration_id"] == right["calibration_id"]
    assert document["calibrations"]["archived"]["calibration_id"] == "keep-me"
    assert document["calibrations"]["right_wrist"]["result_file"] == str(right_path.resolve())
    assert document["calibrations"]["right_wrist"]["T_flange_color"][0][3] == 0.2


@pytest.mark.parametrize("mutation", ["identity", "hash", "intrinsics"])
def test_prepare_camera_extrinsics_rejects_invalid_result_before_write(tmp_path, mutation):
    ros = tmp_path / "ros"
    ros.mkdir()
    shutil.copy2(ROOT / "config/ros/grasp_profiles.yaml", ros / "grasp_profiles.yaml")
    local = ros / "camera_extrinsics.local.yaml"
    local.write_text("calibrations: {}\n", encoding="utf-8")
    before = local.read_text(encoding="utf-8")
    camera_config = yaml.safe_load((ROOT / "config/ros/camera_calibration.yaml").read_text())
    result = solved_result(camera_config, "r")
    if mutation == "identity":
        result["identity"]["serial"] = "wrong-camera"
    elif mutation == "hash":
        result["calibration_id"] = "bad-hash"
    else:
        result["intrinsics_sha256"] = "bad-intrinsics-hash"

    with pytest.raises(ValueError):
        prepare_camera_extrinsics_update(
            tmp_path, {"r": result}, {"r": tmp_path / "result.json"}
        )
    assert local.read_text(encoding="utf-8") == before


def test_atomic_config_write_keeps_existing_mode_owner_and_backup(tmp_path):
    path = tmp_path / "camera.yaml"
    path.write_text("old: true\n", encoding="utf-8")
    path.chmod(0o640)
    old_stat = path.stat()

    backups = write_config_files({path: "new: true\n"})

    assert path.read_text(encoding="utf-8") == "new: true\n"
    assert path.stat().st_mode & 0o777 == 0o640
    assert (path.stat().st_uid, path.stat().st_gid) == (old_stat.st_uid, old_stat.st_gid)
    assert backups[path] == path.with_suffix(".yaml.bak")
    assert backups[path].read_text(encoding="utf-8") == "old: true\n"


def test_repeated_identical_write_keeps_the_last_useful_backup(tmp_path):
    path = tmp_path / "camera.yaml"
    path.write_text("before: true\n", encoding="utf-8")
    backup = write_config_files({path: "after: true\n"})[path]
    backup_mtime = backup.stat().st_mtime_ns

    assert write_config_files({path: "after: true\n"}) == {}
    assert backup.read_text(encoding="utf-8") == "before: true\n"
    assert backup.stat().st_mtime_ns == backup_mtime
