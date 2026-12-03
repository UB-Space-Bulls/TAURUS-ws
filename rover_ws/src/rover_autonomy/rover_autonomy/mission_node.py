#!/usr/bin/env python3
"""
mission_logic node: the ROS 2 shell around mission_core.MissionStateMachine.

Interfaces
----------
Serves:
  run_mission      rover_interfaces/action/RunMission   one mission at a time
  mission/cancel   std_srvs/srv/Trigger                 operator cancel (same as cancelling the action)
Publishes:
  mission/state    rover_interfaces/msg/MissionState    on every transition + 2 Hz heartbeat (latched)
Uses (action clients):
  navigate_to_pose nav2_msgs/action/NavigateToPose      NAVIGATE and SEARCH drive goals
  approach_target  rover_interfaces/action/ApproachTarget   APPROACH (served by the tag-approach node)
Subscribes:
  /detections      apriltag_msgs/msg/AprilTagDetectionArray  ArUco IDs (zed_aruco_detector's output)
  /yolo/detections vision_msgs/msg/Detection2DArray          YOLO labels (zed_yolo_node's output)

All the decisions live in mission_core.py; this file only translates between
ROS messages/actions and the state machine's events and commands.
"""

import dataclasses
import math
import threading
import time
from typing import Callable, Dict, List, Set

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from std_srvs.srv import Trigger

from rover_interfaces.action import ApproachTarget, RunMission
from rover_interfaces.msg import MissionState

from rover_autonomy import mission_core as core
from rover_autonomy.ros_util import shutdown_quietly

# Detection message packages are optional at import time so the node still
# runs (with a warning) in an image that predates them.
try:
    from apriltag_msgs.msg import AprilTagDetectionArray
except ImportError:  # pragma: no cover - depends on the image
    AprilTagDetectionArray = None
try:
    from vision_msgs.msg import Detection2DArray
except ImportError:  # pragma: no cover
    Detection2DArray = None

STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: "unknown",
    GoalStatus.STATUS_ACCEPTED: "accepted",
    GoalStatus.STATUS_EXECUTING: "executing",
    GoalStatus.STATUS_CANCELING: "canceling",
    GoalStatus.STATUS_SUCCEEDED: "succeeded",
    GoalStatus.STATUS_CANCELED: "canceled",
    GoalStatus.STATUS_ABORTED: "aborted",
}


def stamp_to_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def pose_to_msg(pose: core.Pose2D, default_frame: str) -> PoseStamped:
    msg = PoseStamped()
    msg.header.frame_id = pose.frame_id or default_frame
    # Zero stamp = "use the latest transform" when Nav2 converts the goal.
    msg.pose.position.x = float(pose.x)
    msg.pose.position.y = float(pose.y)
    msg.pose.orientation.z = math.sin(pose.yaw / 2.0)
    msg.pose.orientation.w = math.cos(pose.yaw / 2.0)
    return msg


class MissionNode(Node):
    def __init__(self, **kwargs):
        super().__init__("mission_logic", **kwargs)

        # ---------------------------------------------------------- parameters
        dynamic = ParameterDescriptor(dynamic_typing=True)
        self._config_fields = {f.name: f for f in dataclasses.fields(core.MissionConfig)}
        defaults = core.MissionConfig()
        for name in self._config_fields:
            self.declare_parameter(name, getattr(defaults, name), dynamic)
        self.declare_parameter("goal_frame", "odom")
        self.declare_parameter("nav_action", "navigate_to_pose")
        self.declare_parameter("approach_action", "approach_target")
        self.declare_parameter("aruco_topic", "/detections")
        self.declare_parameter("aruco_family", "")  # "" = accept any family string
        self.declare_parameter("object_topic", "/yolo/detections")
        self.declare_parameter("tick_rate", 10.0, dynamic)
        self.declare_parameter("server_wait_timeout", 5.0, dynamic)
        # Longest wait for a cancelled Nav2/approach goal to stop before the next one goes out
        self.declare_parameter("handover_timeout", 6.0, dynamic)

        self._goal_frame = self.get_parameter("goal_frame").value
        self._aruco_family = self.get_parameter("aruco_family").value
        self._server_wait = float(self.get_parameter("server_wait_timeout").value)
        config = self._read_config({})

        # ------------------------------------------------------- state machine
        self._lock = threading.RLock()
        self._sm = core.MissionStateMachine(config, clock=self._now)
        self._busy = False                      # a RunMission goal is accepted/executing
        self._mission_id = ""
        self._logged_transitions = 0
        self._deferred: List[Callable[[], List[core.Command]]] = []
        self._distance_remaining = -1.0
        # seq -> client goal handle, and seqs cancelled before the server accepted them
        self._nav_handles: Dict[int, object] = {}
        self._approach_handles: Dict[int, object] = {}
        self._cancel_on_accept: Set[int] = set()
        # Handover between drive goals. Nav2 aborts a new goal that arrives while it's
        # still stopping a cancelled one (even one cancelled by nav2tag), so a new
        # Nav2/approach goal waits until every cancelled goal has reported back.
        self._in_flight: Set[int] = set()       # sent, no result yet
        self._stopping: Dict[int, float] = {}   # cancelled, no result yet -> when (monotonic)
        self._held: List[core.Command] = []     # sends waiting for _stopping to empty

        # --------------------------------------------------------------- ROS IO
        group = ReentrantCallbackGroup()
        self._nav_client = ActionClient(
            self, NavigateToPose, self.get_parameter("nav_action").value, callback_group=group
        )
        self._approach_client = ActionClient(
            self, ApproachTarget, self.get_parameter("approach_action").value,
            callback_group=group,
        )
        self._server = ActionServer(
            self, RunMission, "run_mission",
            execute_callback=self._execute,
            goal_callback=self._on_goal_request,
            cancel_callback=lambda _goal: CancelResponse.ACCEPT,
            callback_group=group,
        )
        self.create_service(Trigger, "mission/cancel", self._on_cancel_service, callback_group=group)

        latched = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._state_pub = self.create_publisher(MissionState, "mission/state", latched)

        # Best effort accepts both reliable and best-effort detector publishers.
        detections_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        if AprilTagDetectionArray is not None:
            self.create_subscription(
                AprilTagDetectionArray, self.get_parameter("aruco_topic").value,
                self._on_aruco, detections_qos, callback_group=group,
            )
        else:
            self.get_logger().warn("apriltag_msgs not installed: ArUco missions can't see markers")
        if Detection2DArray is not None:
            self.create_subscription(
                Detection2DArray, self.get_parameter("object_topic").value,
                self._on_objects, detections_qos, callback_group=group,
            )
        else:
            self.get_logger().warn("vision_msgs not installed: object missions can't see objects")

        tick_rate = float(self.get_parameter("tick_rate").value)
        self.create_timer(1.0 / tick_rate, self._on_tick, callback_group=group)
        self.create_timer(0.5, self._publish_state, callback_group=group)
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self._publish_state()
        self.get_logger().info("mission_logic ready: send a RunMission goal to 'run_mission'")

    # ================================================================ helpers
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _read_config(self, overrides) -> core.MissionConfig:
        values = {}
        for name, field in self._config_fields.items():
            raw = overrides[name] if name in overrides else self.get_parameter(name).value
            values[name] = int(raw) if field.type in (int, "int") else float(raw)
        config = core.MissionConfig(**values)
        config.validate()
        return config

    def _on_set_parameters(self, params) -> SetParametersResult:
        overrides = {p.name: p.value for p in params if p.name in self._config_fields}
        if not overrides:
            return SetParametersResult(successful=True)
        try:
            config = self._read_config(overrides)
        except (TypeError, ValueError) as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        with self._lock:
            self._sm.config = config
        return SetParametersResult(successful=True)

    def _log_new_transitions(self) -> None:
        transitions = self._sm.transitions
        while self._logged_transitions < len(transitions):
            t = transitions[self._logged_transitions]
            self._logged_transitions += 1
            line = f"[{t.from_state} -> {t.to_state}] {t.detail}"
            if t.to_state == core.FAILED:
                self.get_logger().error(f"{line} (reason: {self._sm.failure_reason})")
            elif t.to_state == core.CANCELLED:
                self.get_logger().warn(line)
            else:
                self.get_logger().info(line)
            self._publish_state()

    def _state_msg(self) -> MissionState:
        sm = self._sm
        msg = MissionState()
        msg.stamp = self.get_clock().now().to_msg()
        msg.mission_id = self._mission_id
        msg.state = sm.state
        msg.previous_state = sm.previous_state
        msg.target = sm.target_description()
        msg.detail = sm.detail
        msg.failure_reason = sm.failure_reason
        msg.state_elapsed_sec = float(sm.state_elapsed())
        msg.mission_elapsed_sec = float(sm.mission_elapsed())
        msg.distance_remaining = float(self._distance_remaining if sm.is_active else -1.0)
        msg.nav_failures = sm.nav_failures
        msg.reacquire_attempts = sm.reacquire_attempts
        msg.ignored_detections = sm.ignored_detections
        msg.stale_detections = sm.stale_detections
        return msg

    def _publish_state(self) -> None:
        with self._lock:
            self._state_pub.publish(self._state_msg())

    # ======================================================== command runner
    def _run(self, commands: List[core.Command]) -> None:
        """Carry out the state machine's commands. Caller holds the lock."""
        self._log_new_transitions()  # log the state change before the goals it causes
        for cmd in commands:
            if isinstance(cmd, (core.SendNavGoal, core.SendApproach)):
                if self._stopping:
                    self.get_logger().info(
                        f"goal #{cmd.seq} waits for cancelled goal(s) "
                        f"{sorted(self._stopping)} to stop first"
                    )
                    self._held.append(cmd)
                else:
                    self._send(cmd)
            elif isinstance(cmd, (core.CancelNav, core.CancelApproach)):
                if any(held.seq == cmd.seq for held in self._held):
                    # never sent, so there's nothing to stop
                    self._held = [held for held in self._held if held.seq != cmd.seq]
                elif isinstance(cmd, core.CancelNav):
                    self._cancel_goal(cmd.seq, self._nav_handles)
                else:
                    self._cancel_goal(cmd.seq, self._approach_handles)

    def _send(self, cmd) -> None:
        if isinstance(cmd, core.SendNavGoal):
            self._send_nav(cmd)
        else:
            self._send_approach(cmd)

    def _goal_finished(self, seq: int) -> None:
        """A goal we sent has a result (or was rejected): release held sends if it was the last."""
        self._in_flight.discard(seq)
        if self._stopping.pop(seq, None) is not None and not self._stopping:
            self._release_held()

    def _release_held(self) -> None:
        held, self._held = self._held, []
        for cmd in held:
            self._send(cmd)

    def _send_nav(self, cmd: core.SendNavGoal) -> None:
        self._distance_remaining = -1.0
        if not self._nav_client.server_is_ready():
            self._deferred.append(
                lambda: self._sm.on_nav_result(cmd.seq, False, "Nav2 action server not available")
            )
            return
        goal = NavigateToPose.Goal()
        goal.pose = pose_to_msg(cmd.pose, self._goal_frame)
        self.get_logger().info(
            f"Nav2 goal #{cmd.seq} ({cmd.purpose}): x={cmd.pose.x:.2f} y={cmd.pose.y:.2f} "
            f"yaw={math.degrees(cmd.pose.yaw):.0f} deg in '{goal.pose.header.frame_id}'"
        )
        future = self._nav_client.send_goal_async(goal, feedback_callback=self._on_progress)
        self._in_flight.add(cmd.seq)
        future.add_done_callback(
            lambda f: self._on_goal_response(cmd.seq, f, self._nav_handles, self._on_nav_done)
        )

    def _send_approach(self, cmd: core.SendApproach) -> None:
        self._distance_remaining = -1.0
        if not self._approach_client.server_is_ready():
            self._deferred.append(
                lambda: self._sm.on_approach_result(
                    cmd.seq, False, -1.0, "approach action server not available"
                )
            )
            return
        goal = ApproachTarget.Goal()
        goal.target_type = cmd.target_type
        goal.target_id = cmd.target_id
        goal.target_label = cmd.target_label
        goal.stop_distance = float(cmd.stop_distance)
        future = self._approach_client.send_goal_async(goal, feedback_callback=self._on_progress)
        self._in_flight.add(cmd.seq)
        future.add_done_callback(
            lambda f: self._on_goal_response(
                cmd.seq, f, self._approach_handles, self._on_approach_done
            )
        )

    def _cancel_goal(self, seq: int, handles: Dict[int, object]) -> None:
        if seq in self._in_flight:
            self._stopping[seq] = time.monotonic()
        handle = handles.pop(seq, None)
        if handle is not None:
            handle.cancel_goal_async()
        else:
            self._cancel_on_accept.add(seq)  # not accepted yet: cancel once it is

    def _on_goal_response(self, seq, future, handles, on_done) -> None:
        handle = future.result()
        with self._lock:
            if not handle.accepted:
                self._cancel_on_accept.discard(seq)
                on_done(seq, None, "goal rejected by the server")
                return
            if seq in self._cancel_on_accept:
                self._cancel_on_accept.discard(seq)
                handle.cancel_goal_async()
            else:
                handles[seq] = handle
        handle.get_result_async().add_done_callback(lambda f: on_done(seq, f, ""))

    def _on_progress(self, feedback_msg) -> None:
        self._distance_remaining = float(feedback_msg.feedback.distance_remaining)

    def _on_nav_done(self, seq, future, error: str) -> None:
        with self._lock:
            self._nav_handles.pop(seq, None)
            self._goal_finished(seq)
            if future is None:
                self._run(self._sm.on_nav_result(seq, False, error))
                return
            response = future.result()
            ok = response.status == GoalStatus.STATUS_SUCCEEDED
            detail = STATUS_NAMES.get(response.status, str(response.status))
            error_msg = getattr(response.result, "error_msg", "")
            if error_msg:
                detail = f"{detail}: {error_msg}"
            self._run(self._sm.on_nav_result(seq, ok, detail))

    def _on_approach_done(self, seq, future, error: str) -> None:
        with self._lock:
            self._approach_handles.pop(seq, None)
            self._goal_finished(seq)
            if future is None:
                self._run(self._sm.on_approach_result(seq, False, -1.0, error))
                return
            response = future.result()
            result = response.result
            ok = response.status == GoalStatus.STATUS_SUCCEEDED and result.success
            detail = result.message or STATUS_NAMES.get(response.status, str(response.status))
            self._run(
                self._sm.on_approach_result(seq, ok, float(result.final_distance), detail)
            )

    # ================================================================ inputs
    def _on_aruco(self, msg) -> None:
        stamp = stamp_to_sec(msg.header.stamp)
        with self._lock:
            for det in msg.detections:
                if self._aruco_family and det.family != self._aruco_family:
                    continue
                self._run(self._sm.on_detection(
                    core.Detection(core.TARGET_ARUCO, stamp, target_id=int(det.id))
                ))

    def _on_objects(self, msg) -> None:
        with self._lock:
            for det in msg.detections:
                stamp = stamp_to_sec(det.header.stamp) or stamp_to_sec(msg.header.stamp)
                for hyp in det.results:
                    self._run(self._sm.on_detection(core.Detection(
                        core.TARGET_OBJECT, stamp, label=hyp.hypothesis.class_id,
                        confidence=float(hyp.hypothesis.score),
                    )))

    def _on_tick(self) -> None:
        with self._lock:
            if self._stopping:
                waited = time.monotonic() - min(self._stopping.values())
                if waited > float(self.get_parameter("handover_timeout").value):
                    self.get_logger().warn(
                        f"cancelled goal(s) {sorted(self._stopping)} still haven't stopped "
                        f"after {waited:.1f}s; sending the next goal anyway"
                    )
                    self._stopping.clear()
                    self._release_held()
            deferred, self._deferred = self._deferred, []
            for event in deferred:
                self._run(event())
            self._run(self._sm.tick())

    def _on_cancel_service(self, _request, response):
        with self._lock:
            if not self._sm.is_active:
                response.success = False
                response.message = f"no active mission (state {self._sm.state})"
                return response
            self._run(self._sm.cancel("operator cancelled the mission (mission/cancel service)"))
        response.success = True
        response.message = "mission cancelled"
        return response

    # ======================================================== mission action
    def _on_goal_request(self, _goal) -> GoalResponse:
        with self._lock:
            if self._busy or self._sm.is_active:
                self.get_logger().warn("rejecting RunMission goal: a mission is already running")
                return GoalResponse.REJECT
            self._busy = True
            return GoalResponse.ACCEPT

    def _execute(self, goal_handle):
        try:
            return self._execute_mission(goal_handle)
        except Exception:
            if rclpy.ok():
                raise
            return self._shut_down_result()  # Ctrl+C mid-mission: nobody left to report to
        finally:
            with self._lock:
                self._busy = False

    def _shut_down_result(self):
        return RunMission.Result(
            success=False, final_state=self._sm.state,
            message="mission logic shut down before the mission ended",
        )

    def _execute_mission(self, goal_handle):
        goal = goal_handle.request
        dest = goal.destination
        request = core.MissionRequest(
            target_type=goal.target_type.strip().lower(),
            destination=core.Pose2D(
                dest.pose.position.x, dest.pose.position.y,
                yaw_from_quaternion(dest.pose.orientation),
                dest.header.frame_id or self._goal_frame,
            ),
            target_id=int(goal.target_id),
            target_label=goal.target_label,
            timeout_sec=float(goal.timeout_sec),
        )

        error = request.validate()
        if error:
            return self._reject(goal_handle, core.REASON_INVALID_REQUEST, error)
        missing = [
            name for name, client in (
                (self.get_parameter("nav_action").value, self._nav_client),
                (self.get_parameter("approach_action").value, self._approach_client),
            ) if not client.wait_for_server(timeout_sec=self._server_wait)
        ]
        if missing:
            return self._reject(
                goal_handle, core.REASON_UNAVAILABLE,
                f"action server(s) not available: {', '.join(missing)}",
            )

        with self._lock:
            self._mission_id = bytes(goal_handle.goal_id.uuid).hex()[:8]
            self.get_logger().info(
                f"mission {self._mission_id}: find {request.describe()} near "
                f"({request.destination.x:.2f}, {request.destination.y:.2f}) "
                f"in '{request.destination.frame_id}'"
            )
            self._run(self._sm.start(request))

        feedback = RunMission.Feedback()
        while rclpy.ok():
            with self._lock:
                if goal_handle.is_cancel_requested and self._sm.is_active:
                    self._run(self._sm.cancel("operator cancelled the mission (action cancel)"))
                feedback.state = self._state_msg()
                done = self._sm.is_terminal
            goal_handle.publish_feedback(feedback)
            if done:
                break
            time.sleep(0.2)
        if not rclpy.ok():
            return self._shut_down_result()

        with self._lock:
            sm = self._sm
            result = RunMission.Result(
                success=sm.succeeded, final_state=sm.state, failure_reason=sm.failure_reason,
                message=sm.detail, elapsed_sec=float(sm.mission_elapsed()),
            )
            self._publish_state()
        if sm.succeeded:
            goal_handle.succeed()
        elif sm.state == core.CANCELLED and goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return result

    def _reject(self, goal_handle, reason: str, message: str):
        self.get_logger().error(f"mission refused ({reason}): {message}")
        goal_handle.abort()
        return RunMission.Result(
            success=False, final_state=core.FAILED, failure_reason=reason, message=message,
        )


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        shutdown_quietly()


if __name__ == "__main__":
    main()
