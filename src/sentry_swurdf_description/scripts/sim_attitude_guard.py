#!/usr/bin/env python3
"""Stop the simulated chassis if Gazebo truth roll/pitch exceeds a limit.

The RMUL 2027 simulation uses planar VelocityControl without suspension or
terrain following.  A collision can tip the chassis over while Nav2 keeps
commanding velocity.  This guard watches Gazebo /odom (truth), cancels the
active navigate_to_pose goal, and continuously publishes zero velocity once
|roll| or |pitch| exceeds tilt_threshold_deg.

Reset the latch with:  ros2 service call /sim_attitude_guard/reset std_srvs/srv/Empty
"""
import math
import time

import rclpy
from rclpy.node import Node
from action_msgs.srv import CancelGoal
from example_interfaces.msg import Float32
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_srvs.srv import Empty


def rpy_from_quaternion(q):
    sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
    cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


class SimAttitudeGuard(Node):
    def __init__(self):
        super().__init__('sim_attitude_guard')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('nav_cmd_topic', '/cmd_vel_nav2_result')
        self.declare_parameter('tilt_threshold_deg', 15.0)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('cancel_service', '/navigate_to_pose/_action/cancel_goal')

        self.threshold = float(self.get_parameter('tilt_threshold_deg').value)
        self.tripped = False
        self.last_tilt_deg = 0.0
        self.last_cancel_attempt = 0.0
        self.cancel_future = None

        odom_topic = self.get_parameter('odom_topic').value
        cmd_topic = self.get_parameter('cmd_vel_topic').value
        nav_topic = self.get_parameter('nav_cmd_topic').value
        cancel_service = self.get_parameter('cancel_service').value
        rate = max(1.0, float(self.get_parameter('publish_rate').value))

        self.create_subscription(Odometry, odom_topic, self.on_odom, 10)
        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.nav_pub = self.create_publisher(Twist, nav_topic, 10)
        self.spin_pub = self.create_publisher(Float32, '/cmd_spin', 10)
        self.cancel_client = self.create_client(CancelGoal, cancel_service)
        self.reset_service = self.create_service(Empty, '~/reset', self.on_reset)
        self.timer = self.create_timer(1.0 / rate, self.publish_stop)
        self.get_logger().info(
            f'sim_attitude_guard active: {odom_topic}, threshold={self.threshold:.1f} deg, '
            f'stop topics=[{cmd_topic}, {nav_topic}]'
        )

    def on_reset(self, _request, response):
        self.tripped = False
        self.get_logger().info('sim_attitude_guard reset; motion allowed again')
        return response

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w)):
            return
        roll, pitch, _yaw = rpy_from_quaternion(q)
        tilt_deg = max(abs(math.degrees(roll)), abs(math.degrees(pitch)))
        self.last_tilt_deg = tilt_deg
        if not self.tripped and tilt_deg > self.threshold:
            self.tripped = True
            p = msg.pose.pose.position
            self.get_logger().error(
                f'ATTITUDE STOP: roll={math.degrees(roll):.1f} deg, '
                f'pitch={math.degrees(pitch):.1f} deg > {self.threshold:.1f} deg '
                f'at ({p.x:.2f}, {p.y:.2f}); publishing zero velocity and cancelling goal'
            )
            self.publish_stop()
            self.request_cancel_goal()

    def publish_stop(self):
        if not self.tripped:
            return
        zero = Twist()
        self.cmd_pub.publish(zero)
        self.nav_pub.publish(zero)
        self.spin_pub.publish(Float32(data=0.0))
        self.request_cancel_goal()

    def request_cancel_goal(self):
        now = time.time()
        if now - self.last_cancel_attempt < 1.0:
            return
        if self.cancel_future is not None and not self.cancel_future.done():
            return
        self.last_cancel_attempt = now
        if not self.cancel_client.service_is_ready():
            return
        request = CancelGoal.Request()
        # Empty goal_info (zero UUID, zero stamp) requests cancellation of all
        # active goals for the Nav2 action server.
        self.cancel_future = self.cancel_client.call_async(request)
        self.cancel_future.add_done_callback(self.on_cancel_done)

    def on_cancel_done(self, future):
        try:
            result = future.result()
            self.get_logger().warn(
                f'cancel_goal returned code={result.return_code}, '
                f'canceled_goals={len(result.goals_canceling)}'
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'cancel_goal failed: {exc}')


def main():
    rclpy.init()
    node = SimAttitudeGuard()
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
