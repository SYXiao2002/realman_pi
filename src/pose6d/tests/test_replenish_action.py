"""Behavioral checks of the Action runner with a simulated robot port."""
import threading
import time

import numpy as np
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("realman_msgs")

from pose6d_bridge.material_replenish_node import MaterialReplenishNode


class Port:
    def __init__(self):
        self.renew_count = 0
        self.released = False
        self.release_error = None
        self.renew_error = None

    def context(self):
        return {}

    def lease_uncertain(self):
        return False

    def acquire(self, owner, ttl):
        return "test-token"

    def renew(self, token, ttl):
        assert token == "test-token"
        self.renew_count += 1
        if self.renew_error:
            raise ValueError(self.renew_error)

    def release(self, token):
        assert token == "test-token"
        if self.release_error:
            raise ValueError(self.release_error)
        self.released = True

    def controller_joint_limits(self):
        return [-180] * 6, [180] * 6

    def forward_kinematics(self, joints):
        result = np.eye(4)
        result[:3, 3] = {2: [0, 0, 0], 3: [.1, 0, 0], 4: [.1, 0, .1]}[int(joints[0])]
        return result


class Goal:
    def __init__(self, runner, cancel_during_wait=False):
        self.runner, self.cancel_during_wait = runner, cancel_during_wait
        self.feedback = []
        self.terminal = None
        self.is_cancel_requested = False

    def publish_feedback(self, feedback):
        self.feedback.append((feedback.stage, time.monotonic(), feedback.wait_remaining_sec))
        if self.cancel_during_wait and feedback.stage == "waiting":
            self.is_cancel_requested = True
            self.runner.cancel.set()

    def succeed(self):
        self.terminal = "succeeded"

    def canceled(self):
        self.terminal = "canceled"

    def abort(self):
        self.terminal = "aborted"


class Runner:
    execute = MaterialReplenishNode.execute
    _check_cancel = MaterialReplenishNode._check_cancel
    _feedback = MaterialReplenishNode._feedback

    def __init__(self, *, cancel_on_trajectory=None, fail_on_trajectory=None):
        self.config = {"lease_ttl_sec": .09, "service_timeout_sec": .01, "wait_sec": .16,
                       "orientation_tolerance_deg": 5, "axis_tolerance_m": .01,
                       "waypoints": {name: [i] * 6 for i, name in enumerate(
                           ("home", "transit", "outside", "inside", "raised"))}}
        self.port = Port()
        self.cancel = threading.Event()
        self.busy = threading.Lock()
        self.busy.acquire()
        self.trajectories = []
        self.cancel_on_trajectory = cancel_on_trajectory
        self.fail_on_trajectory = fail_on_trajectory
        self.raised_stopped = None
        self.return_started = None
        self.goal = Goal(self)

    def _trajectory(self, token, points):
        self._check_cancel()
        assert token == "test-token"
        self.trajectories.append(points)
        index = len(self.trajectories)
        if index == 2:
            self.raised_stopped = time.monotonic()
        if index == 3:
            self.return_started = time.monotonic()
        if index == self.cancel_on_trajectory:
            self.goal.is_cancel_requested = True
            self.cancel.set()
        if index == self.fail_on_trajectory:
            raise ValueError("simulated motion failure")


def test_success_runs_all_segments_waits_after_stopping_and_renews_lease():
    runner = Runner()
    result = runner.execute(runner.goal)
    assert result.success and runner.goal.terminal == "succeeded"
    assert [[kind for kind, _ in points] for points in runner.trajectories] == [
        ["movej", "movej", "movej"], ["movel", "movel"],
        ["movel", "movel"], ["movej", "movej"]]
    assert runner.trajectories[0][0][1] == [0] * 6
    assert runner.trajectories[0][-1][1] == [2] * 6
    assert runner.trajectories[-1][-1][1] == [0] * 6
    assert runner.return_started - runner.raised_stopped >= .155
    assert runner.port.renew_count >= 1 and runner.port.released
    waiting = [f for f in runner.goal.feedback if f[0] == "waiting"]
    assert waiting and waiting[0][2] > waiting[-1][2] >= 0


def test_cancel_during_wait_never_starts_return_and_releases_arm():
    runner = Runner()
    runner.goal.cancel_during_wait = True
    result = runner.execute(runner.goal)
    assert not result.success and runner.goal.terminal == "canceled"
    assert len(runner.trajectories) == 2
    assert runner.port.released


def test_cancel_after_approach_never_enters():
    runner = Runner(cancel_on_trajectory=1)
    result = runner.execute(runner.goal)
    assert not result.success and runner.goal.terminal == "canceled"
    assert len(runner.trajectories) == 1
    assert runner.port.released


def test_failed_trajectory_does_not_continue_and_unconfirmed_release_aborts():
    runner = Runner(fail_on_trajectory=2)
    runner.port.release_error = "unknown action outcome"
    result = runner.execute(runner.goal)
    assert not result.success and runner.goal.terminal == "aborted"
    assert "simulated motion failure" in result.message
    assert "unknown action outcome" in result.message
    assert len(runner.trajectories) == 2


def test_failed_lease_renewal_stops_wait_and_aborts_without_return():
    runner = Runner()
    runner.port.renew_error = "lease revoked"
    result = runner.execute(runner.goal)
    assert not result.success and runner.goal.terminal == "aborted"
    assert "lease revoked" in result.message
    assert len(runner.trajectories) == 2
    assert runner.port.released
