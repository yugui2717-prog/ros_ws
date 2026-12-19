#!/usr/bin/env python3
"""Broadcast a flat odom -> base_footprint transform from Gazebo odometry.

The Gazebo model root is sentry_base_link, which is approximately 0.077 m
above the ground.  ROS navigation instead uses:

    odom -> base_footprint -> base_link -> sentry_base_link

This node deliberately keeps odom -> base_footprint flat (z=0 and yaw only);
the wheel-radius offset is supplied by the fixed base_footprint -> base_link
joint in the URDF.
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class OdomTfBroadcaster(Node):
    def __init__(self):
        super().__init__("sentry_odom_tf_broadcaster")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("parent_frame", "odom")
        self.declare_parameter("child_frame", "base_footprint")

        self.declare_parameter("relative_to_initial_pose", False)
        self.relative_to_initial_pose = bool(self.get_parameter("relative_to_initial_pose").value)
        self.initial_pose = None

        self.parent_frame = str(self.get_parameter("parent_frame").value)
        self.child_frame = str(self.get_parameter("child_frame").value)
        self.broadcaster = TransformBroadcaster(self)
        self.subscription = self.create_subscription(
            Odometry,
            str(self.get_parameter("odom_topic").value),
            self.odom_callback,
            20,
        )

    def odom_callback(self, msg):
        pose = msg.pose.pose
        orientation = pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0
            - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
        )

        x = pose.position.x
        y = pose.position.y
        if self.relative_to_initial_pose:
            if self.initial_pose is None:
                self.initial_pose = (x, y, yaw)
            x0, y0, yaw0 = self.initial_pose
            dx, dy = x - x0, y - y0
            x = math.cos(yaw0) * dx + math.sin(yaw0) * dy
            y = -math.sin(yaw0) * dx + math.cos(yaw0) * dy
            yaw -= yaw0

        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            stamp = self.get_clock().now().to_msg()

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = msg.header.frame_id or self.parent_frame
        transform.child_frame_id = self.child_frame
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.translation.z = 0.0
        transform.transform.rotation.z = math.sin(yaw / 2.0)
        transform.transform.rotation.w = math.cos(yaw / 2.0)
        self.broadcaster.sendTransform(transform)


def main(args=None):
    rclpy.init(args=args)
    node = OdomTfBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
