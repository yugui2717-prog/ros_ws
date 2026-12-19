#!/usr/bin/env python3
"""Translate Gazebo joint names to the confirmed URDF without commanding motion."""
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

OLD_TO_NEW = {
    'base_to_gimbal_joint': 'big_yaw_joint',
    'sentry_motor_M3508_1_frame_joint': 'wheel_1_joint',
    'sentry_motor_M3508_2_frame_joint': 'wheel_2_joint',
    'sentry_motor_M3508_3_frame_joint': 'wheel_3_joint',
    'sentry_motor_M3508_4_frame_joint': 'wheel_4_joint',
}


class Adapter(Node):
    def __init__(self):
        super().__init__('correct_urdf_joint_adapter')
        self.declare_parameter('urdf_path', '')
        urdf_path = self.get_parameter('urdf_path').value
        root = ET.parse(urdf_path).getroot()
        self.names = []
        for joint in root.findall('joint'):
            if joint.get('type') in ('revolute', 'continuous', 'prismatic'):
                self.names.append(joint.get('name'))
        self.pub = self.create_publisher(JointState, '/joint_states_correct', 20)
        self.sub = self.create_subscription(
            JointState, '/joint_states', self.callback, qos_profile_sensor_data)
        self.count = 0

    def callback(self, msg):
        old = dict(zip(msg.name, msg.position))
        positions = []
        for name in self.names:
            value = 0.0
            for old_name, new_name in OLD_TO_NEW.items():
                if name == new_name and old_name in old:
                    value = float(old[old_name])
                    break
            positions.append(value)
        out = JointState()
        out.header = msg.header
        out.name = self.names
        out.position = positions
        self.pub.publish(out)
        self.count += 1
        if self.count == 1:
            self.get_logger().info(
                f'forwarding {len(self.names)} joints; map={OLD_TO_NEW}')


def main():
    rclpy.init()
    node = Adapter()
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
