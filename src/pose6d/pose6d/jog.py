"""Geometry and state for a single externally executed suction jog session.

The caller owns robot action execution, state freshness, control ownership,
collision checks and synchronization. This module never sends motion.
"""

import math

import numpy as np

from .geometry import rigid, tcp_target


class JogSession:
    def __init__(self, contact, outward_normal, T_contact_tcp, *, min_m, max_m,
                 max_step_m, position_tolerance_m, angular_tolerance_rad,
                 prepare_distance_m=.04, contact_offset_m=0.0,
                 lift_position_tolerance_m=None, minimum_lift_height_m=0.0):
        self.contact = rigid(contact).copy()
        self.normal = np.asarray(outward_normal, dtype=float).copy()
        self.tool = rigid(T_contact_tcp).copy()
        lift_position_tolerance_m = (position_tolerance_m if lift_position_tolerance_m is None
                                     else lift_position_tolerance_m)
        values = (min_m, max_m, max_step_m, position_tolerance_m, angular_tolerance_rad,
                  lift_position_tolerance_m, prepare_distance_m, contact_offset_m,
                  minimum_lift_height_m)
        if any(not math.isfinite(v) for v in values):
            raise ValueError("jog limits must be finite")
        if (not min_m < 0 or contact_offset_m < 0
                or not min_m <= -contact_offset_m <= max_m
                or not min_m <= 0 < prepare_distance_m <= max_m
                or min(max_step_m, position_tolerance_m, angular_tolerance_rad,
                       lift_position_tolerance_m) <= 0
                or minimum_lift_height_m < 0):
            raise ValueError("invalid jog limits or tolerances")
        tcp_target(self.contact, self.normal, 0, self.tool)
        self.min_m, self.max_m = min_m, max_m
        self.max_step_m = max_step_m
        self.prepare_distance_m = prepare_distance_m
        self.contact_distance_m = -contact_offset_m
        self.position_tolerance_m = position_tolerance_m
        self.angular_tolerance_rad = angular_tolerance_rad
        self.lift_position_tolerance_m = lift_position_tolerance_m
        self.minimum_lift_height_m = minimum_lift_height_m
        self.state = "review"
        self.confirmed_m = None
        self.pending_m = None

    def _check_pose(self, actual_tcp, expected_m):
        expected = tcp_target(self.contact, self.normal, expected_m, self.tool)
        self._check_target_pose(actual_tcp, expected, "position and orientation")

    def _check_target_pose(self, actual_tcp, expected, description, *,
                           position_tolerance_m=None, angular_tolerance_rad=None):
        actual = rigid(actual_tcp)
        position_error = np.linalg.norm(actual[:3, 3] - expected[:3, 3])
        relative = expected[:3, :3].T @ actual[:3, :3]
        angle_error = math.acos(float(np.clip((np.trace(relative) - 1) / 2, -1, 1)))
        position_limit = (self.position_tolerance_m if position_tolerance_m is None
                          else position_tolerance_m)
        angular_limit = (self.angular_tolerance_rad if angular_tolerance_rad is None
                         else angular_tolerance_rad)
        if position_error > position_limit or angle_error > angular_limit:
            raise ValueError(
                f"actual TCP does not match the expected {description}: "
                f"position_error_m={position_error:.6f} (limit {position_limit:.6f}), "
                f"angular_error_rad={angle_error:.6f} (limit {angular_limit:.6f})"
            )

    def prepare(self):
        if self.state != "review":
            raise ValueError("session cannot prepare in its current state")
        self.pending_m = self.prepare_distance_m
        self.state = "preparing"
        return tcp_target(self.contact, self.normal, self.pending_m, self.tool)

    def begin_auto_suction(self, actual_tcp, second_prepare_m):
        if self.state != "ready" or not math.isclose(
                self.confirmed_m, self.prepare_distance_m, rel_tol=0, abs_tol=1e-9):
            raise ValueError("automatic suction requires the confirmed preparation position")
        if not 0 <= second_prepare_m < self.prepare_distance_m:
            raise ValueError("second preparation distance must be between contact and preparation")
        self._check_pose(actual_tcp, self.prepare_distance_m)
        self.pending_m = second_prepare_m
        self.state = "auto_suction"
        return tcp_target(self.contact, self.normal, second_prepare_m, self.tool)

    def begin_blended_auto_approach(self, actual_tcp, second_prepare_m):
        if self.state != "ready" or not math.isclose(
                self.confirmed_m, self.prepare_distance_m, rel_tol=0, abs_tol=1e-9):
            raise ValueError("automatic suction requires the confirmed preparation position")
        if not 0 <= second_prepare_m < self.prepare_distance_m:
            raise ValueError("second preparation distance must be between contact and preparation")
        if second_prepare_m <= self.contact_distance_m:
            raise ValueError("second preparation distance must remain outside the contact position")
        self._check_pose(actual_tcp, self.prepare_distance_m)
        self.pending_m = self.contact_distance_m
        self.state = "auto_suction"
        return (tcp_target(self.contact, self.normal, second_prepare_m, self.tool),
                tcp_target(self.contact, self.normal, self.contact_distance_m, self.tool))

    def finish_blended_auto_approach(self, actual_tcp):
        if self.state != "auto_suction" or not math.isclose(
                self.pending_m, self.contact_distance_m, rel_tol=0, abs_tol=1e-9):
            raise ValueError("blended automatic approach has no pending contact target")
        self._check_pose(actual_tcp, self.contact_distance_m)
        self.confirmed_m, self.pending_m = self.contact_distance_m, None

    def finish_auto_distance(self, actual_tcp):
        if self.state != "auto_suction" or self.pending_m is None:
            raise ValueError("automatic suction has no pending distance target")
        self._check_pose(actual_tcp, self.pending_m)
        self.confirmed_m, self.pending_m = self.pending_m, None

    def begin_auto_distance(self, distance_m):
        if self.state != "auto_suction" or self.pending_m is not None:
            raise ValueError("automatic suction is not ready for its next distance target")
        if not self.min_m <= distance_m <= self.max_m:
            raise ValueError("automatic suction target is outside configured travel")
        self.pending_m = distance_m
        return tcp_target(self.contact, self.normal, distance_m, self.tool)

    def begin_lift(self, actual_tcp, lift_height_m):
        if self.state != "auto_suction" or self.pending_m is not None or not math.isclose(
                self.confirmed_m, self.contact_distance_m, rel_tol=0, abs_tol=1e-9):
            raise ValueError("vertical lift requires confirmed arrival at the suction position")
        self._check_pose(actual_tcp, self.contact_distance_m)
        if not math.isfinite(lift_height_m) or lift_height_m <= 0:
            raise ValueError("lift height must be positive")
        self.lift_start_z = rigid(actual_tcp)[2, 3]
        self.lift_target = rigid(actual_tcp).copy()
        self.lift_target[2, 3] += lift_height_m
        self.state = "lifting"
        return self.lift_target.copy()

    def finish_lift(self, actual_tcp):
        if self.state != "lifting" or not hasattr(self, "lift_target"):
            raise ValueError("vertical lift has no pending target")
        actual = rigid(actual_tcp)
        achieved_height = actual[2, 3] - self.lift_start_z
        if achieved_height < self.minimum_lift_height_m:
            raise ValueError(
                f"vertical lift height {achieved_height:.6f} m is below the configured minimum "
                f"{self.minimum_lift_height_m:.6f} m"
            )
        self._check_target_pose(actual_tcp, self.lift_target, "vertical lift pose",
                                position_tolerance_m=self.lift_position_tolerance_m)
        self.confirmed_m, self.pending_m, self.state = None, None, "lifted"
        del self.lift_target

    def begin_return_home(self, home_pose):
        if self.state != "lifted":
            raise ValueError("return to initial posture requires a confirmed vertical lift")
        self.home_target = rigid(home_pose).copy()
        self.state = "returning_home"

    def finish_return_home(self, actual_tcp):
        if self.state != "returning_home":
            raise ValueError("initial posture has no pending target")
        self._check_target_pose(actual_tcp, self.home_target, "initial posture")
        self.state = "at_home"

    def finish_missed_pick(self):
        if self.state != "at_home":
            raise ValueError("a missed pick can only finish after confirmed arrival at the initial posture")
        self.state = "missed"

    def begin_place(self, actual_tcp, target_pose):
        if self.state != "at_home":
            raise ValueError("placement requires confirmed arrival at the initial posture")
        self._check_target_pose(actual_tcp, self.home_target, "initial posture")
        self.place_target = rigid(target_pose).copy()
        self.state = "placing"
        return self.place_target.copy()

    def begin_blended_transfer(self, home_pose, target_pose):
        if self.state != "lifting":
            raise ValueError("blended transfer requires an active vertical lift")
        self.home_target = rigid(home_pose).copy()
        self.place_target = rigid(target_pose).copy()
        self.confirmed_m, self.pending_m = None, None
        self.state = "transiting_to_place"
        return self.place_target.copy()

    def finish_home_without_place(self, actual_tcp):
        if self.state != "transiting_to_place":
            raise ValueError("home-only transfer is not pending")
        self._check_target_pose(actual_tcp, self.home_target, "initial posture")
        self.state = "at_home"

    def finish_place(self, actual_tcp):
        if self.state not in ("placing", "transiting_to_place") or not hasattr(self, "place_target"):
            raise ValueError("placement has no pending target")
        self._check_target_pose(actual_tcp, self.place_target, "place pose")
        self.state = "placed"

    def begin_return_after_place(self, actual_tcp):
        if self.state != "placed":
            raise ValueError("final return requires confirmed arrival at the place pose")
        self._check_target_pose(actual_tcp, self.place_target, "place pose")
        self.state = "returning_after_place"

    def finish_return_after_place(self, actual_tcp):
        if self.state != "returning_after_place":
            raise ValueError("final return has no pending target")
        self._check_target_pose(actual_tcp, self.home_target, "final initial posture")
        self.state = "completed"
        del self.place_target

    def jog(self, step_m, actual_tcp):
        if self.state != "ready":
            raise ValueError("session is not ready")
        if not math.isfinite(step_m) or step_m == 0 or abs(step_m) > self.max_step_m:
            raise ValueError("invalid jog step")
        try:
            self._check_pose(actual_tcp, self.confirmed_m)
        except ValueError:
            self.state = "blocked"
            raise
        target = self.confirmed_m + step_m
        if not self.min_m <= target <= self.max_m:
            raise ValueError("jog target outside configured limits")
        self.pending_m = target
        self.state = "jogging"
        return tcp_target(self.contact, self.normal, target, self.tool)

    def finish(self, success, actual_tcp=None):
        if self.state not in ("preparing", "jogging"):
            raise ValueError("no motion is pending")
        if not success or actual_tcp is None:
            self.state = "blocked"
            self.pending_m = None
            return
        try:
            self._check_pose(actual_tcp, self.pending_m)
        except ValueError:
            self.state = "blocked"
            self.pending_m = None
            raise
        self.confirmed_m, self.pending_m, self.state = self.pending_m, None, "ready"

    def invalidate(self):
        self.state = "blocked"
        self.pending_m = None
