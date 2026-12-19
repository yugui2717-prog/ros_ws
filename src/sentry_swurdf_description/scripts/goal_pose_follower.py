#!/usr/bin/env python3
"""Move the Gazebo chassis toward RViz's ``/goal_pose``.

This is deliberately a small odom-based point-to-point controller, not Nav2.
It expects a flat planar odom frame and does not use a costmap or avoid
obstacles.  A new goal replaces the current one; a Bool(true) message on the
cancel topic stops motion.
"""

import math

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, String
import tf2_ros
from tf2_geometry_msgs import do_transform_pose


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(orientation):
    norm = math.sqrt(
        orientation.x * orientation.x
        + orientation.y * orientation.y
        + orientation.z * orientation.z
        + orientation.w * orientation.w
    )
    if norm < 1.0e-9:
        raise ValueError("goal quaternion has zero length")
    x = orientation.x / norm
    y = orientation.y / norm
    z = orientation.z / norm
    w = orientation.w / norm
    return math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )


class GoalPoseFollower(Node):
    IDLE = "idle"
    TURN_TO_GOAL = "turn_to_goal"
    DRIVE = "drive_to_goal"
    TURN_TO_FINAL = "turn_to_final_yaw"
    STOPPING = "stopping"

    def __init__(self):
        super().__init__("sentry_goal_pose_follower")

        self.declare_parameter("goal_topic", "/goal_pose")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("cancel_topic", "/sentry/goal_follower/cancel")
        self.declare_parameter("status_topic", "/sentry/goal_follower/status")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("control_rate", 20.0)
        self.declare_parameter("max_linear_speed", 0.30)
        self.declare_parameter("max_angular_speed", 0.80)
        self.declare_parameter("linear_kp", 1.20)
        self.declare_parameter("angular_kp", 1.80)
        self.declare_parameter("min_linear_speed", 0.08)
        self.declare_parameter("min_angular_speed", 0.10)
        self.declare_parameter("xy_tolerance", 0.12)
        self.declare_parameter("yaw_tolerance", 0.12)
        self.declare_parameter("heading_tolerance", 0.12)
        self.declare_parameter("drive_heading_tolerance", 0.25)
        self.declare_parameter("stuck_timeout", 3.0)
        self.declare_parameter("stuck_linear_travel", 0.05)
        self.declare_parameter("stuck_yaw_travel", 0.08)
        self.declare_parameter("odom_timeout", 1.0)
        self.declare_parameter("stop_duration", 0.4)
        self.declare_parameter("goal_timeout", 90.0)

        self.goal_topic = str(self.get_parameter("goal_topic").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.max_linear = float(self.get_parameter("max_linear_speed").value)
        self.max_angular = float(self.get_parameter("max_angular_speed").value)
        self.linear_kp = float(self.get_parameter("linear_kp").value)
        self.angular_kp = float(self.get_parameter("angular_kp").value)
        self.min_linear = float(self.get_parameter("min_linear_speed").value)
        self.min_angular = float(self.get_parameter("min_angular_speed").value)
        self.xy_tolerance = float(self.get_parameter("xy_tolerance").value)
        self.yaw_tolerance = float(self.get_parameter("yaw_tolerance").value)
        self.heading_tolerance = float(
            self.get_parameter("heading_tolerance").value
        )
        self.drive_heading_tolerance = float(
            self.get_parameter("drive_heading_tolerance").value
        )
        self.stuck_timeout = float(self.get_parameter("stuck_timeout").value)
        self.stuck_linear_travel = float(
            self.get_parameter("stuck_linear_travel").value
        )
        self.stuck_yaw_travel = float(
            self.get_parameter("stuck_yaw_travel").value
        )
        self.odom_timeout = float(self.get_parameter("odom_timeout").value)
        self.goal_timeout = float(self.get_parameter("goal_timeout").value)

        self.cmd_pub = self.create_publisher(
            Twist, str(self.get_parameter("cmd_vel_topic").value), 10
        )
        self.status_pub = self.create_publisher(
            String, str(self.get_parameter("status_topic").value), 10
        )
        self.goal_sub = self.create_subscription(
            PoseStamped, self.goal_topic, self.goal_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry,
            str(self.get_parameter("odom_topic").value),
            self.odom_callback,
            20,
        )
        self.cancel_sub = self.create_subscription(
            Bool,
            str(self.get_parameter("cancel_topic").value),
            self.cancel_callback,
            10,
        )

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        control_rate = max(1.0, float(self.get_parameter("control_rate").value))
        self.timer = self.create_timer(1.0 / control_rate, self.control_loop)
        self.stop_ticks = max(
            1,
            int(
                round(
                    float(self.get_parameter("stop_duration").value)
                    * control_rate
                )
            ),
        )

        self.odom = None
        self.last_odom_receive_time = None
        self.goal_x = None
        self.goal_y = None
        self.goal_yaw = None
        self.goal_start_time = None
        self.state = self.IDLE
        self.remaining_stop_ticks = 0
        self.last_cmd_linear = 0.0
        self.last_cmd_angular = 0.0
        self.motion_state = None
        self.motion_window_start = None
        self.motion_window_x = 0.0
        self.motion_window_y = 0.0
        self.motion_window_yaw = 0.0

        self.get_logger().info(
            "Goal follower ready: RViz 2D Goal Pose -> "
            f"{self.goal_topic}; odom={self.odom_frame}; "
            "no map/costmap obstacle avoidance"
        )

    def publish_status(self, text):
        self.status_pub.publish(String(data=text))

    def change_state(self, state, detail=None):
        if state == self.state:
            return
        self.state = state
        if detail:
            self.get_logger().info(detail)
        self.publish_status(state)

    def publish_cmd(self, linear_x, angular_z):
        command = Twist()
        command.linear.x = float(linear_x)
        command.angular.z = float(angular_z)
        self.last_cmd_linear = command.linear.x
        self.last_cmd_angular = command.angular.z
        self.cmd_pub.publish(command)

    def publish_stop(self):
        self.last_cmd_linear = 0.0
        self.last_cmd_angular = 0.0
        self.cmd_pub.publish(Twist())

    def begin_stop(self, outcome):
        self.goal_x = None
        self.goal_y = None
        self.goal_yaw = None
        self.goal_start_time = None
        self.remaining_stop_ticks = self.stop_ticks
        self.state = self.STOPPING
        self.motion_state = None
        self.motion_window_start = None
        self.get_logger().info(outcome)
        self.publish_status(outcome)
        self.publish_stop()

    def odom_callback(self, message):
        self.odom = message
        self.last_odom_receive_time = self.get_clock().now()

    def cancel_callback(self, message):
        if message.data and self.state != self.IDLE:
            self.goal_x = None
            self.goal_y = None
            self.goal_yaw = None
            self.goal_start_time = None
            self.begin_stop("cancelled")

    def goal_callback(self, message):
        source_frame = message.header.frame_id or self.odom_frame
        try:
            if source_frame == self.odom_frame:
                pose = message.pose
            else:
                transform = self.tf_buffer.lookup_transform(
                    self.odom_frame, source_frame, Time()
                )
                pose = do_transform_pose(message.pose, transform)

            goal_x = float(pose.position.x)
            goal_y = float(pose.position.y)
            goal_yaw = yaw_from_quaternion(pose.orientation)
            if not all(math.isfinite(v) for v in (goal_x, goal_y, goal_yaw)):
                raise ValueError("goal contains non-finite values")
        except Exception as error:  # TF and malformed goals must not leave old motion active.
            self.get_logger().error(
                f"Rejected goal {source_frame!r} -> {self.odom_frame!r}: {error}"
            )
            if self.state != self.IDLE:
                self.goal_x = None
                self.goal_y = None
                self.goal_yaw = None
                self.goal_start_time = None
                self.begin_stop("goal rejected")
            return

        self.goal_x = goal_x
        self.goal_y = goal_y
        self.goal_yaw = goal_yaw
        self.goal_start_time = self.get_clock().now()
        self.remaining_stop_ticks = 0
        self.motion_state = None
        self.motion_window_start = None

        if self.odom is not None:
            dx = goal_x - self.odom.pose.pose.position.x
            dy = goal_y - self.odom.pose.pose.position.y
            distance = math.hypot(dx, dy)
        else:
            distance = math.inf

        self.state = self.IDLE
        if distance <= self.xy_tolerance:
            self.change_state(
                self.TURN_TO_FINAL,
                f"Goal accepted at ({goal_x:.2f}, {goal_y:.2f}); "
                "rotating to final yaw",
            )
        else:
            self.change_state(
                self.TURN_TO_GOAL,
                f"Goal accepted at ({goal_x:.2f}, {goal_y:.2f}), "
                f"yaw={goal_yaw:.2f} rad",
            )

    def current_pose(self):
        pose = self.odom.pose.pose
        yaw = yaw_from_quaternion(pose.orientation)
        return pose.position.x, pose.position.y, yaw

    def angular_for_error(self, error, tolerance):
        angular = clamp(
            self.angular_kp * error, -self.max_angular, self.max_angular
        )
        if abs(error) > tolerance and abs(angular) < self.min_angular:
            angular = math.copysign(self.min_angular, error)
        return angular

    def check_stuck(self, now, x, y, yaw):
        """Abort when commands are substantial but the chassis does not move."""
        if self.stuck_timeout <= 0.0:
            return False

        if self.motion_state != self.state or self.motion_window_start is None:
            self.motion_state = self.state
            self.motion_window_start = now
            self.motion_window_x = x
            self.motion_window_y = y
            self.motion_window_yaw = yaw
            return False

        if (now - self.motion_window_start) < Duration(seconds=self.stuck_timeout):
            return False

        if self.state == self.DRIVE and abs(self.last_cmd_linear) >= 0.12:
            traveled = math.hypot(
                x - self.motion_window_x, y - self.motion_window_y
            )
            if traveled < self.stuck_linear_travel:
                self.begin_stop(
                    "aborted: chassis did not translate; likely blocked, "
                    "choose a clear goal"
                )
                return True
        elif self.state in (self.TURN_TO_GOAL, self.TURN_TO_FINAL):
            if abs(self.last_cmd_angular) >= 0.08:
                turned = abs(wrap_angle(yaw - self.motion_window_yaw))
                if turned < self.stuck_yaw_travel:
                    self.begin_stop(
                        "aborted: chassis did not rotate; likely blocked, "
                        "choose a clear goal"
                    )
                    return True

        self.motion_window_start = now
        self.motion_window_x = x
        self.motion_window_y = y
        self.motion_window_yaw = yaw
        return False

    def control_loop(self):
        if self.state == self.IDLE:
            return

        if self.state == self.STOPPING:
            # Send a few zero commands, then stay silent so teleop can take over.
            self.publish_stop()
            self.remaining_stop_ticks -= 1
            if self.remaining_stop_ticks <= 0:
                self.state = self.IDLE
                self.goal_start_time = None
                self.publish_status(self.IDLE)
            return

        if self.odom is None or self.last_odom_receive_time is None:
            self.get_logger().warn(
                "Goal active but waiting for /odom",
                throttle_duration_sec=2.0,
            )
            return

        now = self.get_clock().now()
        odom_age = now - self.last_odom_receive_time
        if odom_age > Duration(seconds=self.odom_timeout):
            self.goal_x = None
            self.goal_y = None
            self.goal_yaw = None
            self.goal_start_time = None
            self.begin_stop("aborted: odometry timed out")
            return

        if (
            self.goal_timeout > 0.0
            and self.goal_start_time is not None
            and (now - self.goal_start_time)
            > Duration(seconds=self.goal_timeout)
        ):
            self.goal_x = None
            self.goal_y = None
            self.goal_yaw = None
            self.goal_start_time = None
            self.begin_stop("aborted: goal timed out (obstacle or blocked path?)")
            return

        try:
            x, y, yaw = self.current_pose()
        except ValueError as error:
            self.goal_x = None
            self.goal_y = None
            self.goal_yaw = None
            self.begin_stop(f"aborted: invalid odom quaternion: {error}")
            return

        if not all(math.isfinite(v) for v in (x, y, yaw)):
            self.begin_stop("aborted: non-finite odom pose")
            return

        if self.check_stuck(now, x, y, yaw):
            return

        dx = self.goal_x - x
        dy = self.goal_y - y
        distance = math.hypot(dx, dy)
        heading = math.atan2(dy, dx)
        heading_error = wrap_angle(heading - yaw)
        final_yaw_error = wrap_angle(self.goal_yaw - yaw)

        if self.state == self.TURN_TO_GOAL:
            if distance <= self.xy_tolerance:
                self.change_state(
                    self.TURN_TO_FINAL, "Position reached; aligning final yaw"
                )
                self.publish_stop()
                return

            if abs(heading_error) > self.heading_tolerance:
                self.publish_cmd(
                    0.0,
                    self.angular_for_error(
                        heading_error, self.heading_tolerance
                    ),
                )
                return

            self.change_state(self.DRIVE, "Heading aligned; driving to goal")

        if self.state == self.DRIVE:
            if distance <= self.xy_tolerance:
                self.change_state(
                    self.TURN_TO_FINAL, "Position reached; aligning final yaw"
                )
                self.publish_stop()
                return

            if abs(heading_error) > self.drive_heading_tolerance:
                self.change_state(
                    self.TURN_TO_GOAL, "Heading error grew; stopping to rotate"
                )
                self.publish_stop()
                return

            linear = clamp(
                self.linear_kp * distance, 0.0, self.max_linear
            )
            if linear > 1.0e-6 and linear < self.min_linear:
                linear = self.min_linear
            angular = clamp(
                self.angular_kp * heading_error,
                -self.max_angular,
                self.max_angular,
            )
            self.publish_cmd(linear, angular)
            return

        if self.state == self.TURN_TO_FINAL:
            # If stopping coasted outside the position tolerance, correct XY again.
            if distance > 1.5 * self.xy_tolerance:
                self.change_state(
                    self.TURN_TO_GOAL, "Position error increased; correcting XY"
                )
                return

            if abs(final_yaw_error) <= self.yaw_tolerance:
                self.goal_x = None
                self.goal_y = None
                self.goal_yaw = None
                self.goal_start_time = None
                self.begin_stop("arrived")
                return

            self.publish_cmd(
                0.0,
                self.angular_for_error(final_yaw_error, self.yaw_tolerance),
            )
            return


def main(args=None):
    rclpy.init(args=args)
    node = GoalPoseFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # rclpy's signal handler can shut down the context while the executor
        # is waiting.  Re-raise genuine runtime failures while still running.
        if rclpy.ok():
            raise
    finally:
        try:
            if rclpy.ok():
                node.publish_stop()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
