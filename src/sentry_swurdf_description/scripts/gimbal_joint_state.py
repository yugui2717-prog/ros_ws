#!/usr/bin/env python3
"""Publish the measured big-yaw joint without commanding the chassis."""

import math
import time

import rclpy
from navigation_serial.msg import ChassisStatus
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


class GimbalJointState(Node):
    def __init__(self):
        super().__init__('gimbal_joint_state')
        self.sign = self.declare_parameter('yaw_sign', 1.0).value
        self.offset = self.declare_parameter('yaw_offset', 0.0).value
        if self.sign not in (-1.0, 1.0) or not math.isfinite(self.offset):
            raise ValueError('yaw_sign must be +1 or -1 and yaw_offset must be finite')
        self.publisher = self.create_publisher(JointState, 'joint_states', 10)
        self.create_subscription(
            ChassisStatus, 'navigation_serial/status', self.on_status, qos_profile_sensor_data
        )
        self.last_valid = time.monotonic()
        self.create_timer(1.0, self.check_feedback)

    def on_status(self, msg):
        # kStatusGimbalValid in navigation_serial/protocol.hpp. gimbal_yaw
        # is already the joint angle relative to the chassis, in radians.
        if not (msg.status & 0x10) or not math.isfinite(msg.gimbal_yaw):
            return
        joint = JointState()
        joint.header.stamp = msg.header.stamp
        joint.name = ['base_to_gimbal_joint']
        angle = self.sign * msg.gimbal_yaw + self.offset
        joint.position = [math.remainder(angle, 2.0 * math.pi)]
        self.publisher.publish(joint)
        self.last_valid = time.monotonic()

    def check_feedback(self):
        if time.monotonic() - self.last_valid > 1.0:
            self.get_logger().warning(
                'Missing valid navigation_serial/status (gimbal flag 0x10). '
                'Chassis TF paused. Check serial input.', throttle_duration_sec=5.0
            )


def main():
    rclpy.init()
    node = GimbalJointState()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
