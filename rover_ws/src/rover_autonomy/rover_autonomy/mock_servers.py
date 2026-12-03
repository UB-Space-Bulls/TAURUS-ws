#!/usr/bin/env python3
"""
SIMULATED action servers for testing mission logic without Nav2 or the
target-approach node. Nothing here moves a robot.

  mock_nav2      serves nav2_msgs/action/NavigateToPose on 'navigate_to_pose'
  mock_approach  serves rover_interfaces/action/ApproachTarget on 'approach_target'

Each one is scripted through parameters (changeable at runtime with
`ros2 param set`):

  mode        succeed | fail | hang   what every goal does (hang = never finishes)
  duration    seconds a goal takes before it succeeds/fails
  fail_first  fail this many goals first, then follow `mode` (for retry demos)

Swap mock_nav2 for the real Nav2 stack with `use_mock_nav:=false` in
mission_sim.launch.py; swap mock_approach for the real tag-approach node once
it serves ApproachTarget.
"""

import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor

from nav2_msgs.action import NavigateToPose
from rover_interfaces.action import ApproachTarget

from rover_autonomy.ros_util import shutdown_quietly

MODES = ("succeed", "fail", "hang")


class ScriptedActionServer(Node):
    """Shared plumbing: parameters, goal counting, the timed execute loop."""

    action_type = None
    default_action_name = ""

    def __init__(self, node_name: str, **kwargs):
        super().__init__(node_name, **kwargs)
        dynamic = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter("mode", "succeed")
        self.declare_parameter("duration", 2.0, dynamic)
        self.declare_parameter("fail_first", 0, dynamic)
        self.declare_parameter("action_name", self.default_action_name)
        self._goals_received = 0
        self._count_lock = threading.Lock()
        # (time.monotonic(), "goal" | "cancelled" | "succeeded" | "failed"), for tests
        self.events = []
        ActionServer(
            self, self.action_type, self.get_parameter("action_name").value,
            execute_callback=self._execute,
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup(),
        )
        self.get_logger().info(
            f"SIMULATED '{self.get_parameter('action_name').value}' server up "
            f"(mode={self.get_parameter('mode').value}, "
            f"duration={self.get_parameter('duration').value}s, "
            f"fail_first={self.get_parameter('fail_first').value})"
        )

    def _outcome(self) -> str:
        with self._count_lock:
            self._goals_received += 1
            number = self._goals_received
        if number <= int(self.get_parameter("fail_first").value):
            return "fail"
        mode = str(self.get_parameter("mode").value)
        if mode not in MODES:
            self.get_logger().error(f"unknown mode '{mode}', using 'fail' (choose from {MODES})")
            return "fail"
        return mode

    def _execute(self, goal_handle):
        outcome = self._outcome()
        duration = max(float(self.get_parameter("duration").value), 0.0)
        start = time.monotonic()
        self.events.append((start, "goal"))
        self.on_start(goal_handle.request)
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.events.append((time.monotonic(), "cancelled"))
                self.get_logger().info("goal cancelled")
                return self.make_result(goal_handle.request, False, "cancelled")
            elapsed = time.monotonic() - start
            if outcome != "hang" and elapsed >= duration:
                break
            fraction = 1.0 if outcome == "hang" or duration == 0 else min(elapsed / duration, 1.0)
            goal_handle.publish_feedback(self.make_feedback(goal_handle.request, fraction))
            time.sleep(0.05)

        if not rclpy.ok():  # shutting down: don't report a result nobody can receive
            return self.make_result(goal_handle.request, False, "shut down")
        if outcome == "succeed":
            self.on_success(goal_handle.request)
            goal_handle.succeed()
            self.events.append((time.monotonic(), "succeeded"))
            self.get_logger().info("goal succeeded (simulated)")
            return self.make_result(goal_handle.request, True, "simulated success")
        goal_handle.abort()
        self.events.append((time.monotonic(), "failed"))
        self.get_logger().warn("goal failed (simulated)")
        return self.make_result(goal_handle.request, False, "simulated failure")

    # Subclasses fill these in
    def on_start(self, request):
        pass

    def on_success(self, request):
        pass

    def make_feedback(self, request, fraction):
        raise NotImplementedError

    def make_result(self, request, ok, message):
        raise NotImplementedError


class MockNav2(ScriptedActionServer):
    """Pretends to drive: remembers where the last successful goal 'left' the rover."""

    action_type = NavigateToPose
    default_action_name = "navigate_to_pose"

    def __init__(self, **kwargs):
        super().__init__("mock_nav2", **kwargs)
        self._x = 0.0
        self._y = 0.0
        self._start_distance = 0.0

    def on_start(self, request):
        p = request.pose.pose.position
        self._start_distance = math.hypot(p.x - self._x, p.y - self._y)

    def on_success(self, request):
        p = request.pose.pose.position
        self._x, self._y = p.x, p.y

    def make_feedback(self, request, fraction):
        fb = NavigateToPose.Feedback()
        fb.distance_remaining = float(self._start_distance * (1.0 - fraction))
        return fb

    def make_result(self, request, ok, message):
        result = NavigateToPose.Result()
        if not ok and hasattr(result, "error_msg"):
            result.error_msg = message
        return result


class MockApproach(ScriptedActionServer):
    """Pretends to approach the target and stop `stop_distance` in front of it."""

    action_type = ApproachTarget
    default_action_name = "approach_target"

    def __init__(self, **kwargs):
        super().__init__("mock_approach", **kwargs)
        dynamic = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter("start_distance", 3.0, dynamic)
        # Where it reports stopping. < 0 = exactly the requested stop_distance.
        self.declare_parameter("final_distance", -1.0, dynamic)

    def _stop_distance(self, request) -> float:
        return float(request.stop_distance) if request.stop_distance > 0 else 0.5

    def make_feedback(self, request, fraction):
        fb = ApproachTarget.Feedback()
        span = float(self.get_parameter("start_distance").value) - self._stop_distance(request)
        fb.distance_remaining = float(max(span, 0.0) * (1.0 - fraction))
        return fb

    def make_result(self, request, ok, message):
        result = ApproachTarget.Result()
        result.success = ok
        final = float(self.get_parameter("final_distance").value)
        result.final_distance = (final if final >= 0 else self._stop_distance(request)) if ok else -1.0
        result.message = message
        return result


def _spin(node):
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        shutdown_quietly()


def main_nav2(args=None):
    rclpy.init(args=args)
    _spin(MockNav2())


def main_approach(args=None):
    rclpy.init(args=args)
    _spin(MockApproach())
