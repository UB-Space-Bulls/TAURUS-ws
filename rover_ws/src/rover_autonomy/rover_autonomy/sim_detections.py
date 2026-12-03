#!/usr/bin/env python3
"""
SIMULATED detections for mission-logic testing. No camera involved.

Publishes on the same topics and message types the real detectors use, so
mission logic can't tell the difference:

  /detections        apriltag_msgs/AprilTagDetectionArray  (like zed_aruco_detector)
  /yolo/detections   vision_msgs/Detection2DArray          (like zed_yolo_node)

It listens to /mission/state to fake "the target is near the destination":
the target only shows up once the mission has been in SEARCH for
`visible_after_sec`, and only while the mission is in one of `visible_states`.
Decoys (wrong IDs/labels) show up during the whole mission.

Parameters (lists are comma-separated strings, e.g. "0,3"):
  aruco_ids, object_labels              the real targets near the destination
  decoy_aruco_ids, decoy_object_labels  wrong targets, always in view while a mission runs
  visible_states      default "SEARCH,APPROACH,VERIFY"
  visible_after_sec   seconds into the first SEARCH before the target appears
  lose_after_sec      target disappears for good after being visible this long (0 = never)
  stamp_age_sec       stamp every detection this many seconds in the past (stale demo)
  confidence          YOLO score to report
  rate                publish rate in Hz
"""

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import ParameterDescriptor

from rover_interfaces.msg import MissionState

from rover_autonomy.ros_util import shutdown_quietly

try:
    from apriltag_msgs.msg import AprilTagDetection, AprilTagDetectionArray
except ImportError:  # pragma: no cover
    AprilTagDetection = AprilTagDetectionArray = None
try:
    from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
except ImportError:  # pragma: no cover
    Detection2D = Detection2DArray = ObjectHypothesisWithPose = None

ACTIVE = ("NAVIGATE", "SEARCH", "APPROACH", "VERIFY")


def parse_list(value):
    if value is None:
        return []
    if isinstance(value, (list, tuple)):
        return [str(item).strip() for item in value if str(item).strip()]
    return [item.strip() for item in str(value).split(",") if item.strip()]


class SimDetections(Node):
    def __init__(self, **kwargs):
        super().__init__("sim_detections", **kwargs)
        dynamic = ParameterDescriptor(dynamic_typing=True)
        # Dynamic so `-p aruco_ids:=5` (parsed as an int) works as well as "5,3".
        self.declare_parameter("aruco_ids", "5", dynamic)
        self.declare_parameter("decoy_aruco_ids", "0", dynamic)
        self.declare_parameter("object_labels", "", dynamic)
        self.declare_parameter("decoy_object_labels", "", dynamic)
        self.declare_parameter("aruco_family", "4x4_50")
        self.declare_parameter("visible_states", "SEARCH,APPROACH,VERIFY")
        self.declare_parameter("visible_after_sec", 3.0, dynamic)
        self.declare_parameter("lose_after_sec", 0.0, dynamic)
        self.declare_parameter("stamp_age_sec", 0.0, dynamic)
        self.declare_parameter("confidence", 0.9, dynamic)
        self.declare_parameter("rate", 5.0, dynamic)
        self.declare_parameter("frame_id", "sim_camera_optical_frame")
        self.declare_parameter("aruco_topic", "/detections")
        self.declare_parameter("object_topic", "/yolo/detections")

        self._mission_id = None
        self._state = "IDLE"
        self._search_started = None
        self._visible_since = None

        latched = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(MissionState, "mission/state", self._on_state, latched)

        self._aruco_pub = None
        self._object_pub = None
        if AprilTagDetectionArray is not None:
            self._aruco_pub = self.create_publisher(
                AprilTagDetectionArray, self.get_parameter("aruco_topic").value, 10
            )
        else:
            self.get_logger().warn("apriltag_msgs not installed: no simulated ArUco detections")
        if Detection2DArray is not None:
            self._object_pub = self.create_publisher(
                Detection2DArray, self.get_parameter("object_topic").value, 10
            )
        else:
            self.get_logger().warn("vision_msgs not installed: no simulated object detections")

        self.create_timer(1.0 / float(self.get_parameter("rate").value), self._publish)
        self.get_logger().info(
            f"SIMULATED detections: targets aruco={self.get_parameter('aruco_ids').value!r} "
            f"objects={self.get_parameter('object_labels').value!r}, decoys "
            f"aruco={self.get_parameter('decoy_aruco_ids').value!r} "
            f"objects={self.get_parameter('decoy_object_labels').value!r}"
        )

    def _on_state(self, msg: MissionState) -> None:
        if msg.mission_id != self._mission_id:  # new mission: forget the last one
            self._mission_id = msg.mission_id
            self._search_started = None
            self._visible_since = None
        self._state = msg.state
        if msg.state == "SEARCH" and self._search_started is None:
            self._search_started = self.get_clock().now()

    def _targets_visible(self, now) -> bool:
        if self._state not in parse_list(self.get_parameter("visible_states").value):
            return False
        if self._search_started is None:
            return False
        delay = float(self.get_parameter("visible_after_sec").value)
        if (now - self._search_started).nanoseconds * 1e-9 < delay:
            return False
        if self._visible_since is None:
            self._visible_since = now
            self.get_logger().info("target now in view (simulated)")
        lose_after = float(self.get_parameter("lose_after_sec").value)
        if lose_after > 0 and (now - self._visible_since).nanoseconds * 1e-9 >= lose_after:
            return False
        return True

    def _publish(self) -> None:
        now = self.get_clock().now()
        active = self._state in ACTIVE
        visible = active and self._targets_visible(now)
        stamp = (now - Duration(seconds=float(self.get_parameter("stamp_age_sec").value))).to_msg()
        frame = self.get_parameter("frame_id").value

        ids = parse_list(self.get_parameter("decoy_aruco_ids").value) if active else []
        if visible:
            ids += parse_list(self.get_parameter("aruco_ids").value)
        labels = parse_list(self.get_parameter("decoy_object_labels").value) if active else []
        if visible:
            labels += parse_list(self.get_parameter("object_labels").value)

        if self._aruco_pub is not None:
            msg = AprilTagDetectionArray()
            msg.header.stamp = stamp
            msg.header.frame_id = frame
            for tag in ids:
                msg.detections.append(
                    AprilTagDetection(family=self.get_parameter("aruco_family").value, id=int(tag))
                )
            self._aruco_pub.publish(msg)
        if self._object_pub is not None:
            msg = Detection2DArray()
            msg.header.stamp = stamp
            msg.header.frame_id = frame
            for label in labels:
                det = Detection2D()
                det.header = msg.header
                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id = label
                hyp.hypothesis.score = float(self.get_parameter("confidence").value)
                det.results.append(hyp)
                msg.detections.append(det)
            self._object_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimDetections()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        shutdown_quietly()
