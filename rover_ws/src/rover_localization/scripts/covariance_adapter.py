#!/usr/bin/env python3
"""Validate simulation inputs and give FAST-LIO's unstated uncertainty a floor."""
import copy
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus


def valid_stamp(stamp):
    return stamp.sec > 0 or stamp.nanosec > 0


class CovarianceAdapter(Node):
    def __init__(self):
        super().__init__('covariance_adapter')
        self.odom_pub = self.create_publisher(Odometry, '/localization/fastlio_odom', 10)
        self.fix_pub = self.create_publisher(NavSatFix, '/localization/gnss_fix', 10)
        self.create_subscription(Odometry, '/odom', self.odometry, 10)
        self.create_subscription(NavSatFix, '/gnss/fix', self.fix, 10)

    def odometry(self, message):
        if (not valid_stamp(message.header.stamp) or message.header.frame_id != 'odom'
                or message.child_frame_id != 'base_link'):
            return
        result = copy.deepcopy(message)
        # FAST-LIO's pinned build has zero covariance. These conservative
        # simulation floors are assumptions, not measured estimator accuracy.
        for index, floor in ((0, 0.04), (7, 0.04), (14, 1.0),
                             (21, 1.0), (28, 1.0), (35, 0.01)):
            value = result.pose.covariance[index]
            if not math.isfinite(value) or value <= 0:
                result.pose.covariance[index] = floor
        for index, floor in ((0, 0.09), (7, 0.09), (14, 1.0),
                             (21, 1.0), (28, 1.0), (35, 0.04)):
            value = result.twist.covariance[index]
            if not math.isfinite(value) or value <= 0:
                result.twist.covariance[index] = floor
        self.odom_pub.publish(result)

    def fix(self, message):
        if (not valid_stamp(message.header.stamp) or message.header.frame_id != 'gnss_link'
                or message.status.status < NavSatStatus.STATUS_FIX
                or not all(math.isfinite(v) for v in
                           (message.latitude, message.longitude, message.altitude))):
            return
        result = copy.deepcopy(message)
        for index, floor in ((0, 1.0), (4, 1.0), (8, 4.0)):
            value = result.position_covariance[index]
            if not math.isfinite(value) or value <= 0:
                result.position_covariance[index] = floor
        if result.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN:
            result.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.fix_pub.publish(result)


def main():
    rclpy.init()
    node = CovarianceAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
