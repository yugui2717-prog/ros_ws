#!/usr/bin/env python3
"""Coordinate the GM6020_2 pitch four-bar in Gazebo.

The URDF keeps a tree so RViz can display every link, while its mimic tags are
not turned into a closed-loop physics constraint by Gazebo.  This node turns
one high-level pitch (rocker angle) or GM6020_2 motor command into consistent
targets for all four actuated joints and repeats them to hold the linkage.

Input topics (ROS 2):
  /sentry/joint/sentry_gimbal_to_pitch_joint/cmd_pos
  /sentry/joint/sentry_motor_GM6020_2_frame_joint/cmd_pos
  /sentry/joint/sentry_gimbal_to_crank_joint/cmd_pos
  /sentry/joint/sentry_crank_to_coupler_joint/cmd_pos

A command on any of the four original joint topics is interpreted as a
desired value for that link.  The corresponding crank angle is recovered and
all four Gazebo targets are solved together.  For example, a pitch command is
not applied independently to the pitch joint while the other links stay at
zero.

Outputs are deliberately separate from the input topic names so the node does
not subscribe to its own output.  They are bridged to the corresponding
Gazebo JointPositionController topics.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from pitch_linkage_publisher import (
    BRANCH_SIGN,
    COUPLER,
    CRANK,
    INPUT as MOTOR,
    PITCH,
    four_bar,
)


THETA_MIN = -0.5
THETA_MAX = 0.5

OUTPUT_TOPICS = {
    MOTOR: "/sentry/gz/pitch/motor/cmd_pos",
    CRANK: "/sentry/gz/pitch/crank/cmd_pos",
    COUPLER: "/sentry/gz/pitch/coupler/cmd_pos",
    PITCH: "/sentry/gz/pitch/rocker/cmd_pos",
}


class GazeboPitchController(Node):
    def __init__(self):
        super().__init__("gazebo_pitch_controller")

        self.publish_rate = float(
            self.declare_parameter("publish_rate", 20.0).value
        )
        self.feedback_gain = float(
            self.declare_parameter("position_feedback_gain", 0.0).value
        )
        self.max_feedback_correction = float(
            self.declare_parameter("max_feedback_correction", 0.12).value
        )
        self.theta = 0.0
        self.targets = {joint: 0.0 for joint in OUTPUT_TOPICS}
        self.actual_positions = {}
        self.warned_out_of_range = False

        self.cmd_publishers = {
            joint: self.create_publisher(Float64, topic, 10)
            for joint, topic in OUTPUT_TOPICS.items()
        }

        for joint in OUTPUT_TOPICS:
            self.create_subscription(
                Float64,
                f"/sentry/joint/{joint}/cmd_pos",
                lambda msg, commanded_joint=joint: self.command_callback(
                    commanded_joint, float(msg.data)
                ),
                10,
            )

        # Gazebo's inner joint PID has a small but visible gravity droop.
        # A slow outer position loop biases each coordinated target by the
        # measured error.  The correction is bounded so a stale joint state
        # cannot command a large unsafe step.
        self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_states_callback,
            qos_profile_sensor_data,
        )

        period = 1.0 / max(self.publish_rate, 1.0)
        self.timer = self.create_timer(period, self.publish_targets)
        self.publish_targets()

    @staticmethod
    def output_value(joint, theta):
        if joint == CRANK:
            return theta
        pitch, coupler = four_bar(theta, BRANCH_SIGN)
        if joint == PITCH:
            return pitch
        if joint == COUPLER:
            return coupler
        if joint == MOTOR:
            # GM6020_2 local +Z is opposite gimbal +Z.
            return -theta
        raise ValueError(f"Unsupported pitch linkage joint: {joint}")

    def solve_theta(self, commanded_joint, desired):
        """Invert the monotonic CAD four-bar map over the allowed travel."""
        low = THETA_MIN
        high = THETA_MAX
        value_low = self.output_value(commanded_joint, low)
        value_high = self.output_value(commanded_joint, high)
        minimum = min(value_low, value_high)
        maximum = max(value_low, value_high)

        if desired < minimum - 1e-6 or desired > maximum + 1e-6:
            raise ValueError(
                f"{commanded_joint}={desired:.4f} rad is outside "
                f"[{minimum:.4f}, {maximum:.4f}]"
            )

        desired = min(max(desired, minimum), maximum)
        increasing = value_high > value_low
        for _ in range(48):
            middle = 0.5 * (low + high)
            value_middle = self.output_value(commanded_joint, middle)
            if increasing:
                if value_middle < desired:
                    low = middle
                else:
                    high = middle
            else:
                if value_middle > desired:
                    low = middle
                else:
                    high = middle
        return 0.5 * (low + high)

    def update_theta(self, theta):
        if not THETA_MIN <= theta <= THETA_MAX:
            raise ValueError(
                f"crank theta {theta:.4f} rad is outside "
                f"[{THETA_MIN:.4f}, {THETA_MAX:.4f}]"
            )

        pitch, coupler = four_bar(theta, BRANCH_SIGN)
        self.theta = theta
        self.targets = {
            MOTOR: -theta,
            CRANK: theta,
            COUPLER: coupler,
            PITCH: pitch,
        }
        self.warned_out_of_range = False
        self.publish_targets()

    def joint_states_callback(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name in OUTPUT_TOPICS:
                self.actual_positions[name] = float(position)

    def reject_command(self, commanded_joint, desired, error):
        if not self.warned_out_of_range:
            self.get_logger().warning(
                f"Rejected {commanded_joint}={desired:.4f}: {error}; "
                "holding the last valid four-bar target."
            )
            self.warned_out_of_range = True

    def command_callback(self, commanded_joint, desired):
        try:
            if commanded_joint == CRANK:
                theta = desired
                if not THETA_MIN <= theta <= THETA_MAX:
                    raise ValueError(
                        f"crank theta {theta:.4f} rad is outside "
                        f"[{THETA_MIN:.4f}, {THETA_MAX:.4f}]"
                    )
            else:
                theta = self.solve_theta(commanded_joint, desired)
            self.update_theta(theta)
        except ValueError as error:
            self.reject_command(commanded_joint, desired, error)

    def publish_targets(self):
        for joint, publisher in self.cmd_publishers.items():
            target = float(self.targets[joint])
            command = target
            actual = self.actual_positions.get(joint)
            if actual is not None and self.feedback_gain > 0.0:
                error = target - actual
                correction = max(
                    -self.max_feedback_correction,
                    min(
                        self.max_feedback_correction,
                        self.feedback_gain * error,
                    ),
                )
                command += correction
            publisher.publish(Float64(data=float(command)))


def main(args=None):
    rclpy.init(args=args)
    node = GazeboPitchController()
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
