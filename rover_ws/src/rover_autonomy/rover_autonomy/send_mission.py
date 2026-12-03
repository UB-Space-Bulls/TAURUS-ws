#!/usr/bin/env python3
"""
Send a mission and watch it run. Ctrl+C cancels it (operator cancellation).

  ros2 run rover_autonomy send_mission --aruco 5 --x 4 --y 1
  ros2 run rover_autonomy send_mission --object bottle --x 4 --y 1 --frame odom --timeout 120

Exit code: 0 = COMPLETE, 1 = FAILED/CANCELLED/refused, 2 = couldn't reach the mission node.
"""

import argparse
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args

from rover_interfaces.action import RunMission

from rover_autonomy.ros_util import shutdown_quietly


def parse_args(argv):
    parser = argparse.ArgumentParser(description="Send a RunMission goal and print its progress.")
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument("--aruco", type=int, metavar="ID", help="ArUco marker ID to find")
    target.add_argument("--object", metavar="LABEL", help="YOLO class name to find, e.g. bottle")
    parser.add_argument("--x", type=float, required=True, help="destination x (m)")
    parser.add_argument("--y", type=float, required=True, help="destination y (m)")
    parser.add_argument("--yaw", type=float, default=0.0, help="heading at the destination (deg)")
    parser.add_argument("--frame", default="", help="destination frame (default: node's goal_frame)")
    parser.add_argument("--timeout", type=float, default=0.0, help="mission time limit (s), 0 = default")
    parser.add_argument("--server-wait", type=float, default=10.0,
                        help="seconds to wait for the mission node")
    return parser.parse_args(argv)


def build_goal(args) -> RunMission.Goal:
    goal = RunMission.Goal()
    if args.aruco is not None:
        goal.target_type = RunMission.Goal.TARGET_ARUCO
        goal.target_id = args.aruco
    else:
        goal.target_type = RunMission.Goal.TARGET_OBJECT
        goal.target_id = -1
        goal.target_label = args.object
    goal.destination.header.frame_id = args.frame
    goal.destination.pose.position.x = args.x
    goal.destination.pose.position.y = args.y
    yaw = math.radians(args.yaw)
    goal.destination.pose.orientation.z = math.sin(yaw / 2.0)
    goal.destination.pose.orientation.w = math.cos(yaw / 2.0)
    goal.timeout_sec = args.timeout
    return goal


def wait_for(node, future, timeout_sec=None) -> bool:
    """Spin until `future` is done, in short slices so Ctrl+C always gets through."""
    deadline = None if timeout_sec is None else time.monotonic() + timeout_sec
    while not future.done():
        if deadline is not None and time.monotonic() >= deadline:
            break
        rclpy.spin_once(node, timeout_sec=0.1)
    return future.done()


def main(argv=None):
    argv = remove_ros_args(sys.argv if argv is None else argv)[1:]
    args = parse_args(argv)
    # Keep Python's own Ctrl+C handling so we can still cancel the goal afterwards.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("send_mission")
    client = ActionClient(node, RunMission, "run_mission")
    last = {"line": None}

    def on_feedback(msg):
        s = msg.feedback.state
        line = f"[{s.state}] {s.detail}"
        if line != last["line"]:
            last["line"] = line
            print(f"{s.mission_elapsed_sec:6.1f}s  {line}", flush=True)

    try:
        if not client.wait_for_server(timeout_sec=args.server_wait):
            print("mission node not found (is 'run_mission' being served?)", file=sys.stderr)
            return 2
        send_future = client.send_goal_async(build_goal(args), feedback_callback=on_feedback)
        wait_for(node, send_future)
        handle = send_future.result()
        if not handle.accepted:
            print("mission rejected: another mission is already running", file=sys.stderr)
            return 1
        result_future = handle.get_result_async()
        try:
            wait_for(node, result_future)
        except KeyboardInterrupt:
            print("\ncancelling the mission...", flush=True)
            handle.cancel_goal_async()
            # Short: the mission answers a cancel within a fraction of a second, and when
            # a whole launch is shutting down, the mission node may already be gone.
            wait_for(node, result_future, timeout_sec=3.0)
        if not result_future.done():
            print("no result from the mission node", file=sys.stderr)
            return 1
        result = result_future.result().result
        reason = f" ({result.failure_reason})" if result.failure_reason else ""
        print(f"\n==> {result.final_state}{reason} after {result.elapsed_sec:.1f}s: {result.message}")
        return 0 if result.success else 1
    except KeyboardInterrupt:
        return 1
    finally:
        node.destroy_node()
        shutdown_quietly()


if __name__ == "__main__":
    sys.exit(main())
