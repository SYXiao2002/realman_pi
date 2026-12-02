from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")
from realman_msgs.srv import TaskControl
from realman_robot_driver.realman_driver_node import RealManDriverNode
from realman_robot_driver.motion_coordinator import ArmOwnership


def test_task_admission_logs_server_boundary_timings_without_tokens():
    logs = []
    driver = SimpleNamespace(arm_id="r", arm_ownership=ArmOwnership(),
                             get_logger=lambda: SimpleNamespace(info=logs.append))
    request = TaskControl.Request(operation=TaskControl.Request.ACQUIRE, owner_id="test", ttl_sec=15.)
    response = RealManDriverNode._task_control(driver, request, TaskControl.Response())
    assert response.success and response.task_token
    token = response.task_token
    request = TaskControl.Request(operation=TaskControl.Request.RELEASE, task_token=token)
    response = RealManDriverNode._task_control(driver, request, TaskControl.Response())
    assert response.success and not response.leased
    assert any("operation=ACQUIRE phase=begin" in line for line in logs)
    assert any("operation=ACQUIRE phase=end" in line and "elapsed_ms=" in line for line in logs)
    assert any("operation=RELEASE phase=end" in line for line in logs)
    assert all(token not in line for line in logs)
