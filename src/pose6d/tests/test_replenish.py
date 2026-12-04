import numpy as np
import pytest

from pose6d.replenish import linear_targets, validate_config


def config():
    return {"arm": "r", "tool_name": "tcpsuck", "velocity_percent": 20,
            "blend_radius_percent": 20, "wait_sec": 3, "timeout_sec": 60,
            "service_timeout_sec": 3, "lease_ttl_sec": 15, "joint_tolerance_deg": .25,
            "orientation_tolerance_deg": 5, "axis_tolerance_m": .01,
            "waypoints": {name: [0] * 6 for name in ("home", "transit", "outside", "inside", "raised")}}


def pose(x, y, z):
    value = np.eye(4)
    value[:3, 3] = (x, y, z)
    return value


def test_linear_targets_hold_taught_orientation_and_exact_axes():
    outside, inside, raised = linear_targets(
        pose(0, 0, .2), pose(.1, 0, .201), pose(.101, 0, .25),
        orientation_tolerance_deg=5, axis_tolerance_m=.01)
    assert inside[2, 3] == outside[2, 3]
    assert raised[:2, 3] == pytest.approx(inside[:2, 3])
    assert raised[:3, :3] == pytest.approx(outside[:3, :3])


def test_linear_targets_reject_large_teaching_error():
    with pytest.raises(ValueError, match="heights differ"):
        linear_targets(pose(0, 0, 0), pose(.1, 0, .02), pose(.1, 0, .1),
                       orientation_tolerance_deg=5, axis_tolerance_m=.01)
    rotated = pose(.1, 0, 0)
    rotated[:2, :2] = [[0, -1], [1, 0]]
    with pytest.raises(ValueError, match="orientation differs"):
        linear_targets(pose(0, 0, 0), rotated, pose(.1, 0, .1),
                       orientation_tolerance_deg=5, axis_tolerance_m=.01)


@pytest.mark.parametrize("field,value", [("velocity_percent", 0), ("blend_radius_percent", 101),
                                         ("wait_sec", -1), ("lease_ttl_sec", 5)])
def test_config_rejects_invalid_parameters(field, value):
    cfg = config()
    cfg[field] = value
    with pytest.raises(ValueError):
        validate_config(cfg)
