"""ROS Action for the configured right-arm replenishment sequence."""
import math
from pathlib import Path
import threading
import time
import uuid

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from realman_msgs.action import ExecuteTrajectory, MaterialReplenish
from realman_msgs.msg import MotionWaypoint

from grasp_bridge.geometry import to_pose
from grasp_bridge.profiles import default_config_root, read_yaml
from pose6d.replenish import linear_targets, validate_config
from .motion_ros import MotionRosPort


class MaterialReplenishNode(Node):
    def __init__(self):
        super().__init__("material_replenish")
        self.config = validate_config(read_yaml(Path(default_config_root()) / "ros/material_replenish.yaml"))
        self.port = MotionRosPort(self, self.config["arm"], self.config, {})
        self.group = ReentrantCallbackGroup()
        self.busy = threading.Lock()
        self.cancel = threading.Event()
        self.server = ActionServer(self, MaterialReplenish, "/material_replenish",
                                   execute_callback=self.execute, goal_callback=self.goal,
                                   cancel_callback=self.cancel_goal, callback_group=self.group)

    def goal(self, request):
        if not request.start or not self.busy.acquire(blocking=False):
            return GoalResponse.REJECT
        self.cancel.clear()
        return GoalResponse.ACCEPT

    def cancel_goal(self, goal_handle):
        self.cancel.set()
        return CancelResponse.ACCEPT

    def _feedback(self, handle, stage, detail, remaining=0.0):
        feedback = MaterialReplenish.Feedback()
        feedback.stage, feedback.detail = stage, detail
        feedback.wait_remaining_sec = float(max(remaining, 0.0))
        handle.publish_feedback(feedback)

    def _check_cancel(self):
        if self.cancel.is_set():
            raise InterruptedError("补料已停止")

    def _waypoint(self, kind, value, blend):
        point = MotionWaypoint()
        point.command = ExecuteTrajectory.Goal.MOVEJ if kind == "movej" else ExecuteTrajectory.Goal.MOVEL
        if kind == "movej":
            point.joint_degrees = list(value)
        else:
            point.pose_position_m, point.pose_quaternion_wxyz = to_pose(value)
        point.velocity_percent = self.config["velocity_percent"]
        point.blend_radius_percent = blend
        return point

    def _trajectory(self, token, points):
        """Submit once, observe the terminal result and verify the last target."""
        self._check_cancel()
        port, cfg = self.port, self.config
        port.context()
        port.validate(token)
        self._check_cancel()
        if not port.trajectory_action.wait_for_server(timeout_sec=cfg["service_timeout_sec"]):
            raise TimeoutError("机械臂轨迹 Action 不可用")
        self._check_cancel()
        request = ExecuteTrajectory.Goal()
        request.reference_type, request.reference_name = request.BASE, "base"
        request.timeout_sec, request.task_token = float(cfg["timeout_sec"]), token
        request.waypoints = [self._waypoint(kind, value, cfg["blend_radius_percent"] if i + 1 < len(points) else 0)
                             for i, (kind, value) in enumerate(points)]
        with port.goal_lock:
            port.unknown_action = True
        future = port.trajectory_action.send_goal_async(request)
        try:
            handle = port._wait_future(future, cfg["service_timeout_sec"], operation="补料轨迹提交")
        except Exception:
            if not future.done():
                future.add_done_callback(port._cancel_late_goal)
            try:
                port.interrupt()
            except Exception:
                pass
            raise
        if not handle.accepted:
            with port.goal_lock:
                port.unknown_action = False
            raise ValueError("机械臂拒绝补料轨迹")
        with port.goal_lock:
            port.active_goal = handle
        try:
            result_future = handle.get_result_async()
        except Exception:
            port.interrupt()
            raise
        deadline = time.monotonic() + cfg["timeout_sec"] + cfg["service_timeout_sec"]
        cancel_sent = False
        try:
            while time.monotonic() < deadline:
                if self.cancel.is_set() and not cancel_sent:
                    handle.cancel_goal_async()
                    cancel_sent = True
                if result_future.done():
                    wrapped = result_future.result()
                    result = wrapped.result
                    with port.goal_lock:
                        port.unknown_action = False
                    if self.cancel.is_set():
                        raise InterruptedError("补料已停止：" + result.message)
                    if (wrapped.status != GoalStatus.STATUS_SUCCEEDED or not result.success
                            or result.terminal_state != ExecuteTrajectory.Result.SUCCEEDED
                            or result.api2_status != 0 or result.completed_waypoints != len(points)):
                        raise ValueError("补料轨迹执行失败：" + result.message)
                    self._verify_final(*points[-1])
                    return
                time.sleep(.01)
            raise TimeoutError("补料轨迹结果超时，机械臂状态待确认")
        except Exception:
            with port.goal_lock:
                outcome_unknown = port.unknown_action
            if outcome_unknown:
                try:
                    port.interrupt()
                finally:
                    if not result_future.done():
                        result_future.add_done_callback(port._observe_late_result)
            raise
        finally:
            with port.goal_lock:
                port.active_goal = None

    def _verify_final(self, kind, value):
        self._check_cancel()
        if kind == "movej":
            actual = np.rad2deg(self.port._settled_joints(self.cancel))
            if np.max(np.abs(actual - np.asarray(value))) > self.config["joint_tolerance_deg"]:
                raise ValueError("关节终点未到位")
        else:
            actual = self.port.current(self.cancel)
            position_error = np.linalg.norm(actual[:3, 3] - value[:3, 3])
            relative = actual[:3, :3].T @ value[:3, :3]
            angle = math.degrees(math.acos(float(np.clip((np.trace(relative) - 1) / 2, -1, 1))))
            if position_error > .005 or angle > self.config["orientation_tolerance_deg"]:
                raise ValueError("TCP 终点未到位或姿态偏差过大")
        self._check_cancel()

    def execute(self, handle):
        token = None
        renew_stop = threading.Event()
        renew_error = []
        renew_thread = None
        outcome, message = "aborted", "补料失败"
        try:
            self._feedback(handle, "validating", "正在检查补料配置和机械臂")
            self._check_cancel()
            self.port.context()
            if self.port.lease_uncertain():
                raise ValueError("上一次运动或占用结果未知，不能重复执行")
            token = self.port.acquire("material_replenish:" + uuid.uuid4().hex, self.config["lease_ttl_sec"])
            self._check_cancel()

            def renew():
                while not renew_stop.wait(self.config["lease_ttl_sec"] / 3):
                    try:
                        self.port.renew(token, self.config["lease_ttl_sec"])
                    except Exception as error:
                        renew_error.append(str(error))
                        self.cancel.set()
                        return
            renew_thread = threading.Thread(target=renew, daemon=True)
            renew_thread.start()
            limits = self.port.controller_joint_limits()
            self._check_cancel()
            points = self.config["waypoints"]
            for name, joints in points.items():
                if np.any(np.asarray(joints) < limits[0]) or np.any(np.asarray(joints) > limits[1]):
                    raise ValueError(f"补料关节点 {name} 超过控制器软限位")
            self.port.context()
            taught = []
            for name in ("outside", "inside", "raised"):
                self._check_cancel()
                taught.append(self.port.forward_kinematics(points[name]))
            outside, inside, raised = linear_targets(
                *taught, orientation_tolerance_deg=self.config["orientation_tolerance_deg"],
                axis_tolerance_m=self.config["axis_tolerance_m"])
            self._check_cancel()
            self._feedback(handle, "approach", "经 home、过渡到水平未进入点")
            self._trajectory(token, [("movej", points["home"]), ("movej", points["transit"]),
                                     ("movej", points["outside"])])
            self._check_cancel()
            self._feedback(handle, "enter_raise", "水平进入并上升")
            self._trajectory(token, [("movel", inside), ("movel", raised)])
            self._check_cancel()
            until = time.monotonic() + self.config["wait_sec"]
            while True:
                self._check_cancel()
                remaining = until - time.monotonic()
                if remaining <= 0:
                    break
                self._feedback(handle, "waiting", "等待物料下来", remaining)
                self.cancel.wait(min(.1, remaining))
            self._feedback(handle, "lower_exit", "水平下降并退出")
            self._trajectory(token, [("movel", inside), ("movel", outside)])
            self._check_cancel()
            self._feedback(handle, "return_home", "经渡点返回 home")
            self._trajectory(token, [("movej", points["transit"]), ("movej", points["home"])])
            self._check_cancel()
            outcome, message = "succeeded", "补料完成，已返回 home"
        except InterruptedError as error:
            outcome, message = ("aborted", "机械臂占用续期失败：" + renew_error[0]) if renew_error else ("canceled", str(error))
        except Exception as error:
            outcome, message = "aborted", str(error)
        finally:
            renew_stop.set()
            if renew_thread:
                renew_thread.join(timeout=2 * self.config["service_timeout_sec"] + 1)
            if renew_thread and renew_thread.is_alive():
                outcome, message = "aborted", message + "；占用续期结果未知，未释放机械臂"
            elif token:
                try:
                    self.port.release(token)
                except Exception as error:
                    outcome, message = "aborted", message + "；机械臂占用未确认释放：" + str(error)
            if outcome == "succeeded" and self.cancel.is_set():
                outcome, message = (("aborted", "机械臂占用续期失败：" + renew_error[0])
                                    if renew_error else ("canceled", "补料已停止"))
        result = MaterialReplenish.Result()
        result.success, result.message = outcome == "succeeded", message
        try:
            if outcome == "succeeded":
                handle.succeed()
            elif outcome == "canceled":
                # rclpy changes the goal to CANCELING immediately after the
                # cancel callback returns, which can race this worker thread.
                deadline = time.monotonic() + 1.0
                while not handle.is_cancel_requested and time.monotonic() < deadline:
                    time.sleep(.005)
                if handle.is_cancel_requested:
                    handle.canceled()
                else:
                    result.message = "停止请求状态未知：" + result.message
                    handle.abort()
            else:
                handle.abort()
        finally:
            self.busy.release()
        return result


def main(args=None):
    rclpy.init(args=args)
    node = MaterialReplenishNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
