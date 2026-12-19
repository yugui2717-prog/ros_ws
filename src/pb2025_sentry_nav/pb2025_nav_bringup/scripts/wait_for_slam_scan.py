#!/usr/bin/env python3
"""Start slam_toolbox only after valid scans and odom->base TF are available.

slam_toolbox accepts its first scan unconditionally. If that first scan is
empty, later scans must satisfy minimum_travel_distance before being accepted;
in place rotation does not clear that gate. This primer keeps a LaserScan
subscriber alive, which also starts pointcloud_to_laserscan's cloud input, and
then execs the real sync_slam_toolbox_node with the original ROS arguments.
"""

import math
import os
import sys
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


class ScanPrimer(Node):
    def __init__(self):
        super().__init__("slam_scan_primer")
        self.declare_parameter("scan_topic", "obstacle_scan")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_footprint")
        self.scan_topic = self.get_parameter("scan_topic").value
        self.odom_frame = self.get_parameter("odom_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.good_streak = 0
        self.ready = False
        self.create_subscription(
            LaserScan, self.scan_topic, self.scan_callback,
            rclpy.qos.qos_profile_sensor_data,
        )

    def scan_callback(self, msg):
        if self.ready:
            return
        finite = sum(
            math.isfinite(value) and msg.range_min <= value <= msg.range_max
            for value in msg.ranges
        )
        if finite < 20:
            self.good_streak = 0
            return
        try:
            # Use the latest TF instead of the exact scan stamp: the raw lidar
            # cloud stamp can be a fraction of a millisecond ahead of the
            # odom->base update (117.300000 vs 117.299875), which made this
            # blocking 0.2 s lookup fail forever and left slam_toolbox as a
            # primer holding "No map received".
            self.tf_buffer.lookup_transform(
                self.odom_frame, self.base_frame, rclpy.time.Time(),
                Duration(seconds=0.2),
            )
        except Exception:
            self.good_streak = 0
            return
        self.good_streak += 1
        if self.good_streak >= 3:
            self.ready = True
            self.get_logger().info(
                f"scan/TF ready ({finite} valid ranges); starting slam_toolbox"
            )


def main():
    # Keep the launch-provided namespace, remappings and params-file arguments.
    rclpy.init(args=sys.argv)
    node = ScanPrimer()
    deadline = time.monotonic() + 120.0
    try:
        while rclpy.ok() and not node.ready and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not node.ready:
            node.get_logger().error(
                "timed out waiting for valid obstacle_scan and odom->base TF"
            )
            return 1
        prefix = get_package_prefix("slam_toolbox")
        binary = os.path.join(
            prefix, "lib", "slam_toolbox", "sync_slam_toolbox_node"
        )
        node.destroy_node()
        rclpy.shutdown()
        os.execv(binary, [binary] + sys.argv[1:])
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
