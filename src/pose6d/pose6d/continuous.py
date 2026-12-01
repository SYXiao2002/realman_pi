"""Target filtering helpers for the continuous suction runner."""

import numpy as np

from .geometry import rigid


class MissedTargetCooldown:
    """Temporarily exclude recently missed targets by their BASE-frame pose."""

    def __init__(self, *, cycles=3, distance_m=0.04):
        if type(cycles) is not int or cycles < 1:
            raise ValueError("cooldown cycles must be a positive integer")
        if type(distance_m) not in (int, float) or not np.isfinite(distance_m) or distance_m <= 0:
            raise ValueError("cooldown distance must be positive and finite")
        self.cycles = cycles
        self.distance_m = float(distance_m)
        self._entries = []

    def add(self, position_base, cycle):
        position = np.asarray(position_base, dtype=np.float64)
        if position.shape != (3,) or not np.isfinite(position).all():
            raise ValueError("missed target position must contain three finite BASE coordinates")
        if type(cycle) is not int or cycle < 1:
            raise ValueError("cycle must be a positive integer")
        self._entries.append((cycle + self.cycles, position.copy()))

    def contains(self, position_base, cycle):
        position = np.asarray(position_base, dtype=np.float64)
        if position.shape != (3,) or not np.isfinite(position).all():
            return False
        self.prune(cycle)
        return any(np.linalg.norm(position - missed) <= self.distance_m
                   for until, missed in self._entries if cycle <= until)

    def prune(self, cycle):
        self._entries = [(until, position) for until, position in self._entries if cycle <= until]

    def filter_batch(self, results, T_base_camera, cycle):
        """Return safe, non-cooled batch rows and the number cooled this cycle."""
        base_camera = rigid(T_base_camera)
        self.prune(cycle)
        eligible, cooled = [], 0
        for item in results:
            if (item.get("status") != "ok" or item.get("pose_reliable") is not True
                    or item.get("selection_status") != "eligible"
                    or item.get("suction_ready") is not True
                    or not isinstance(item.get("suction_grasp_id"), str)
                    or not item["suction_grasp_id"]):
                continue
            try:
                T_base_object = base_camera @ rigid(item.get("T_camera_object"))
            except (TypeError, ValueError):
                continue
            item_with_base_pose = {**item, "T_base_object": T_base_object.tolist()}
            if self.contains(T_base_object[:3, 3], cycle):
                cooled += 1
                continue
            eligible.append(item_with_base_pose)
        return eligible, cooled

