#!/usr/bin/env python3
"""Publish exact GM6020_2 four-bar pitch linkage joint positions.

The URDF intentionally contains a tree (gimbal -> crank -> coupler and
gimbal -> pitch).  This node closes the loop mathematically.  Joint state
publisher GUI hides the three dependent sliders because the URDF joints have
mimic tags; the values below override its linear mimic approximations.

All planar vectors are expressed in sentry_gimbal_link, whose rotation axis is
+Z.  The GM6020_2 joint's local +Z points along gimbal -Z, hence theta=-q_motor.
"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

INPUT = 'sentry_motor_GM6020_2_frame_joint'
CRANK = 'sentry_gimbal_to_crank_joint'
COUPLER = 'sentry_crank_to_coupler_joint'
PITCH = 'sentry_gimbal_to_pitch_joint'

# Measured from the CAD export, in the gimbal x-y plane (metres).
O_MOTOR = (-0.06669831028749995, 0.07247629289352001)
O_PITCH = (0.00474627191873002, 0.14949503883877)
A_INITIAL = (-0.02732441435972999, 0.06542673124269)
B_INITIAL = (-0.03728482920874998, 0.1448042432529)


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1])


def add(a, b):
    return (a[0] + b[0], a[1] + b[1])


def mul(a, scale):
    return (a[0] * scale, a[1] * scale)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1]


def norm(a):
    return math.hypot(a[0], a[1])


def rotate(a, angle):
    c = math.cos(angle)
    s = math.sin(angle)
    return (c * a[0] - s * a[1], s * a[0] + c * a[1])


def wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


CRANK_RADIUS = norm(sub(A_INITIAL, O_MOTOR))
ROCKER_LENGTH = norm(sub(B_INITIAL, O_PITCH))
COUPLER_LENGTH = norm(sub(B_INITIAL, A_INITIAL))
RHO_INITIAL = math.atan2(
    B_INITIAL[1] - O_PITCH[1], B_INITIAL[0] - O_PITCH[0],
)
BETA_INITIAL = math.atan2(
    B_INITIAL[1] - A_INITIAL[1], B_INITIAL[0] - A_INITIAL[0],
)


def four_bar(theta, branch_sign):
    """Return (pitch angle, coupler-relative angle) for crank angle theta."""
    a = add(O_MOTOR, rotate(sub(A_INITIAL, O_MOTOR), theta))
    v = sub(O_PITCH, a)
    distance = norm(v)
    if distance < 1e-12:
        raise ValueError('crank pin coincides with pitch pivot')

    u = mul(v, 1.0 / distance)
    perpendicular = (-u[1], u[0])

    # Circle-centre intersection: A radius c (coupler), O_pitch radius b.
    along = (
        COUPLER_LENGTH ** 2 - ROCKER_LENGTH ** 2 + distance ** 2
    ) / (2.0 * distance)
    height_squared = COUPLER_LENGTH ** 2 - along ** 2
    if height_squared < -1e-8:
        raise ValueError('GM6020_2 command is outside the four-bar travel')
    height = math.sqrt(max(0.0, height_squared))

    base = add(a, mul(u, along))
    b = add(base, mul(perpendicular, branch_sign * height))

    rho = math.atan2(b[1] - O_PITCH[1], b[0] - O_PITCH[0])
    beta = math.atan2(b[1] - a[1], b[0] - a[0])
    pitch = wrap_angle(rho - RHO_INITIAL)
    # The coupler joint is a child of the crank, so subtract crank rotation.
    coupler = wrap_angle(beta - BETA_INITIAL - theta)
    return pitch, coupler


def determine_branch_sign():
    """Select the CAD assembly mode once, at theta=0."""
    a = A_INITIAL
    v = sub(O_PITCH, a)
    distance = norm(v)
    u = mul(v, 1.0 / distance)
    perpendicular = (-u[1], u[0])
    along = (
        COUPLER_LENGTH ** 2 - ROCKER_LENGTH ** 2 + distance ** 2
    ) / (2.0 * distance)
    height = math.sqrt(max(0.0, COUPLER_LENGTH ** 2 - along ** 2))
    base = add(a, mul(u, along))
    plus = add(base, mul(perpendicular, height))
    minus = add(base, mul(perpendicular, -height))
    return 1.0 if norm(sub(plus, B_INITIAL)) <= norm(sub(minus, B_INITIAL)) else -1.0


BRANCH_SIGN = determine_branch_sign()


class PitchLinkagePublisher(Node):
    def __init__(self):
        super().__init__('pitch_linkage_publisher')
        self.branch_sign = BRANCH_SIGN
        self.last_valid = (0.0, 0.0)
        self.warned_out_of_travel = False
        self.subscription = self.create_subscription(
            JointState, 'joint_states_raw', self.joint_states_callback, 10,
        )
        self.publisher = self.create_publisher(JointState, 'joint_states', 10)

    def joint_states_callback(self, msg):
        positions = list(msg.position)
        names = list(msg.name)
        index = {name: i for i, name in enumerate(names)}

        if INPUT not in index:
            self.get_logger().warning(
                f'{INPUT} missing from /joint_states_raw; using zero',
                throttle_duration_sec=5.0,
            )
            motor_q = 0.0
        else:
            motor_q = positions[index[INPUT]]

        theta = -motor_q
        try:
            pitch_q, coupler_q = four_bar(theta, self.branch_sign)
            self.last_valid = (pitch_q, coupler_q)
        except ValueError as error:
            if not self.warned_out_of_travel:
                self.get_logger().warning(
                    f'{error}; holding the last valid pitch/coupler solution. '
                    'Use the GM6020_2 slider within its configured limits.'
                )
                self.warned_out_of_travel = True
            pitch_q, coupler_q = self.last_valid

        values = {
            CRANK: theta,
            COUPLER: coupler_q,
            PITCH: pitch_q,
        }
        original_count = len(names)
        for name, value in values.items():
            if name in index:
                positions[index[name]] = value
            else:
                index[name] = len(names)
                names.append(name)
                positions.append(value)

        # Keep optional velocity/effort arrays rectangular if a dependent
        # joint was absent from the incoming message and had to be appended.
        appended_count = len(names) - original_count
        if appended_count and len(msg.velocity) == original_count:
            msg.velocity = list(msg.velocity) + [0.0] * appended_count
        if appended_count and len(msg.effort) == original_count:
            msg.effort = list(msg.effort) + [0.0] * appended_count

        msg.name = names
        msg.position = positions
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PitchLinkagePublisher()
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
