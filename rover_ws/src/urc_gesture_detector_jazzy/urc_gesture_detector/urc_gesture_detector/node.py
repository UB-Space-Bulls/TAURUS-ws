import json
import math
from pathlib import Path
import signal
from threading import Event, Lock
import time
import uuid

import cv2
from cv_bridge import CvBridge, CvBridgeError
from message_filters import ApproximateTimeSynchronizer, Subscriber
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image
from std_msgs.msg import Int32, String

from .depth import torso_depth
from .detector import Detector
from .gestures import draw_status_panel, send_command, status_rows


class GestureNode(Node):
    def __init__(self):
        super().__init__("urc_gesture_detector")
        share = Path(get_package_share_directory("urc_gesture_detector"))
        self.declare_parameters("", [
            ("model_path", str(share / "models/yolo11n-pose.pt")),
            ("color_topic", "/camera/camera/color/image_raw"),
            ("depth_topic", "/camera/camera/aligned_depth_to_color/image_raw"),
            ("device", "cpu"), ("long_range", False), ("manual_target", False),
            ("require_hips", False), ("shoulder_frame", False),
            ("max_gap_sec", 0.25), ("sync_slop_sec", 0.015),
        ])
        def setting(name):
            return self.get_parameter(name).value

        slop, gap = setting("sync_slop_sec"), setting("max_gap_sec")
        if not (math.isfinite(slop) and slop > 0 and math.isfinite(gap) and gap > 0):
            raise ValueError("sync_slop_sec and max_gap_sec must be finite and positive")
        model_file = Path(setting("model_path")).expanduser()
        if not model_file.is_file():
            raise FileNotFoundError(f"Pose model missing: {model_file}")
        self.detector = Detector(str(model_file), setting("device"), setting("long_range"),
                                 gap, setting("manual_target"), setting("require_hips"),
                                 setting("shoulder_frame"))
        self.bridge = CvBridge()
        self.session = uuid.uuid4().hex
        self.sequence = 0
        self.previous_stamp = None
        self.latest_pair = None
        self.pair_lock = Lock()
        self.last_pair_time = time.monotonic()
        self.intents = self.create_publisher(String, "/urc/gesture_intent", 10)
        self.status = self.create_publisher(String, "/urc/gesture/status", 1)
        self.debug = self.create_publisher(Image, "/urc/gesture/debug_image", 1)
        self.create_subscription(Int32, "/urc/gesture/select_target", self.on_select, 10)
        # Keep receiving while inference runs. Only the newest matched pair is retained.
        self.camera_group = MutuallyExclusiveCallbackGroup()
        self.color = Subscriber(self, Image, setting("color_topic"),
                                qos_profile=qos_profile_sensor_data, callback_group=self.camera_group)
        self.depth = Subscriber(self, Image, setting("depth_topic"),
                                qos_profile=qos_profile_sensor_data, callback_group=self.camera_group)
        self.sync = ApproximateTimeSynchronizer([self.color, self.depth], queue_size=5, slop=slop)
        self.sync.registerCallback(self.receive_pair)
        self.create_timer(0.01, self.process_latest)
        self.create_timer(5.0, self.check_streams)
        self.get_logger().info(f"Waiting for {setting('color_topic')} and {setting('depth_topic')}. "
                               "Start with both arms down.")

    def receive_pair(self, color, depth):
        with self.pair_lock:
            self.latest_pair = (color, depth)
            self.last_pair_time = time.monotonic()

    def check_streams(self):
        if time.monotonic() - self.last_pair_time > 5:
            self.get_logger().warning("Waiting for synchronized RGB and aligned depth. "
                                      "Check topic names, rates, and header timestamps.")

    def on_select(self, message):
        if message.data < -1:
            self.get_logger().warning("Use a track ID or -1 to clear the selection.")
            return
        self.detector.select(None if message.data == -1 else message.data)

    def process_latest(self):
        with self.pair_lock:
            pair, self.latest_pair = self.latest_pair, None
        if pair is None:
            return
        color, depth_msg = pair
        if ((color.width, color.height) != (depth_msg.width, depth_msg.height)
                or not color.header.frame_id or color.header.frame_id != depth_msg.header.frame_id):
            self.get_logger().warning("RGB and depth must share dimensions and a color optical frame. "
                                      "Check align_depth.enable.", throttle_duration_sec=5.0)
            return
        if depth_msg.encoding not in ("16UC1", "32FC1"):
            self.get_logger().warning(f"Unsupported depth encoding {depth_msg.encoding}",
                                      throttle_duration_sec=5.0)
            return
        try:
            frame = np.ascontiguousarray(self.bridge.imgmsg_to_cv2(color, "bgr8"))
            depth = self.bridge.imgmsg_to_cv2(depth_msg, "passthrough")
        except (CvBridgeError, ValueError, TypeError) as exc:
            self.get_logger().warning(f"Image conversion failed: {exc}", throttle_duration_sec=5.0)
            return
        stamp = color.header.stamp.sec * 1_000_000_000 + color.header.stamp.nanosec
        if self.previous_stamp == stamp:
            return
        frames_per_second = 0.0
        if self.previous_stamp is not None:
            if stamp < self.previous_stamp:
                self.detector.reset_stream()
            else:
                frames_per_second = 1e9 / (stamp - self.previous_stamp)
        self.previous_stamp = stamp
        timestamp = stamp / 1e9
        obs = self.detector.observe(frame, timestamp)
        depth_m = torso_depth(depth, depth_msg.encoding, obs.keypoints, obs.confidence,
                              self.detector.geometry.kp_conf)
        target_id = self.detector.lock.target_id
        if obs.fired:
            self.sequence += 1
            send_command(obs.confirmed, dict(session_id=self.session, sequence=self.sequence,
                         track_id=target_id, source_time=timestamp, target_depth_m=depth_m,
                         camera_frame=color.header.frame_id), self.intents)
        state = dict(source_time=timestamp, camera_frame=color.header.frame_id, track_id=target_id,
                     visible_ids=obs.ids, target_status=obs.target_status, raw=obs.raw,
                     last_command=obs.confirmed, armed=self.detector.holds.armed,
                     hold_progress=round(obs.progress, 3), reason=obs.detail["reason"],
                     target_depth_m=depth_m)
        self.status.publish(String(data=json.dumps(state, allow_nan=False)))
        if self.debug.get_subscription_count():
            annotated = obs.result.plot()
            if obs.index is not None:
                box = obs.result.boxes.xyxy[obs.index].cpu().numpy().astype(int)
                cv2.rectangle(annotated, tuple(box[:2]), tuple(box[2:]), (0, 255, 255), 2)
                if obs.keypoints is not None:
                    for j in self.detector.required:
                        point = obs.keypoints[j]
                        if obs.confidence[j] >= self.detector.geometry.kp_conf and np.isfinite(point).all():
                            cv2.circle(annotated, tuple(point.astype(int)), 3, (0, 255, 255), -1)
            rows = status_rows(obs.raw, obs.confirmed, obs.progress, "GESTURE", target_id,
                               frames_per_second,
                               self.detector.holds.armed, obs.detail, obs.target_status)
            rows.append("Chest depth: unavailable" if depth_m is None else f"Chest depth: {depth_m:.2f} m")
            msg = self.bridge.cv2_to_imgmsg(draw_status_panel(annotated, rows), "bgr8")
            msg.header = color.header
            self.debug.publish(msg)


def main(args=None):
    # Let an in-flight inference finish before tearing down the ROS publishers.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stopping = Event()
    old_handlers = {sig: signal.signal(sig, lambda *_: stopping.set())
                    for sig in (signal.SIGINT, signal.SIGTERM)}
    node = None
    executor = MultiThreadedExecutor(num_threads=2)
    try:
        node = GestureNode()
        executor.add_node(node)
        while rclpy.ok() and not stopping.is_set():
            executor.spin_once(timeout_sec=0.25)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)
