"""Validated geometry and configuration for the replenishment sequence."""
import math

import numpy as np

from .geometry import rigid


def validate_config(config):
    if not isinstance(config, dict):
        raise ValueError("material replenishment configuration must be a mapping")
    result = dict(config)
    if result.get("arm") != "r":
        raise ValueError("material replenishment is configured for the right arm only")
    if not isinstance(result.get("tool_name"), str) or not result["tool_name"]:
        raise ValueError("tool_name must name the taught controller TCP")
    for name, low, high in (("velocity_percent", 1, 100), ("blend_radius_percent", 0, 100)):
        value = result.get(name)
        if type(value) is not int or not low <= value <= high:
            raise ValueError(f"{name} must be an integer in {low}..{high}")
    for name in ("wait_sec", "timeout_sec", "service_timeout_sec", "lease_ttl_sec",
                 "joint_tolerance_deg", "orientation_tolerance_deg", "axis_tolerance_m"):
        value = result.get(name)
        if (type(value) not in (int, float) or not math.isfinite(value)
                or value < 0 or (name != "wait_sec" and value == 0)):
            raise ValueError(f"{name} must be finite and {'non-negative' if name == 'wait_sec' else 'positive'}")
    if result["lease_ttl_sec"] <= result["service_timeout_sec"] * 2:
        raise ValueError("lease_ttl_sec must exceed twice the service timeout")
    points = result.get("waypoints")
    if not isinstance(points, dict):
        raise ValueError("waypoints must be a mapping")
    result["waypoints"] = {}
    for name in ("home", "transit", "outside", "inside", "raised"):
        values = points.get(name)
        if not isinstance(values, (list, tuple)) or len(values) != 6:
            raise ValueError(f"waypoints.{name} must contain six joint angles")
        if any(type(v) not in (int, float) or not math.isfinite(v) for v in values):
            raise ValueError(f"waypoints.{name} must contain finite joint angles")
        result["waypoints"][name] = [float(v) for v in values]
    return result


def linear_targets(outside, inside, raised, *, orientation_tolerance_deg, axis_tolerance_m):
    """Preserve the taught outside orientation, project small teaching errors to axes."""
    outside, inside, raised = (rigid(x).copy() for x in (outside, inside, raised))
    for name, target in (("inside", inside), ("raised", raised)):
        relative = outside[:3, :3].T @ target[:3, :3]
        angle = math.degrees(math.acos(float(np.clip((np.trace(relative) - 1) / 2, -1, 1))))
        if angle > orientation_tolerance_deg:
            raise ValueError(f"{name} TCP orientation differs from outside by {angle:.3f} degrees")
    if abs(inside[2, 3] - outside[2, 3]) > axis_tolerance_m:
        raise ValueError("inside and outside TCP heights differ beyond axis_tolerance_m")
    if np.linalg.norm(raised[:2, 3] - inside[:2, 3]) > axis_tolerance_m:
        raise ValueError("raised and inside TCP horizontal positions differ beyond axis_tolerance_m")
    inside[2, 3] = outside[2, 3]
    raised[:2, 3] = inside[:2, 3]
    inside[:3, :3] = outside[:3, :3]
    raised[:3, :3] = outside[:3, :3]
    return outside, inside, raised
