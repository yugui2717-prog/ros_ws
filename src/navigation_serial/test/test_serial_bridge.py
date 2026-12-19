"""Transport tests. Uses only a local PTY and process-specific ROS namespace."""
import binascii
import os
import pty
import select
import signal
import struct
import subprocess
import time
import tty

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from navigation_serial.msg import ChassisStatus
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import UInt8MultiArray


def status_frame(seq, status=0x39):
    payload = struct.pack('<IIfffffBB', seq * 20, seq, 0, 0, 0, 0.27, 0.13, status, 0)
    body = bytes([1, 2, seq % 256, 30]) + payload
    return b'\xa5\x5a' + body + struct.pack('<H', binascii.crc_hqx(body, 0xffff))


class Port:
    def __init__(self):
        self.master, self.slave = pty.openpty()
        tty.setraw(self.slave)
        self.path = os.ttyname(self.slave)
        self.seq = 0
        self.status = 0x39
        self.frozen = False
        self.buffer = b''
        self.output = []
        self.commands = []

    def poll(self, feedback=True):
        if feedback:
            if not self.frozen:
                self.seq += 1
            os.write(self.master, status_frame(self.seq, self.status))
        if select.select([self.master], [], [], 0)[0]:
            self.buffer += os.read(self.master, 4096)
        while len(self.buffer) >= 8 and len(self.buffer) >= 8 + self.buffer[5]:
            size = 8 + self.buffer[5]
            frame, self.buffer = self.buffer[:size], self.buffer[size:]
            assert frame[:3] == b'\xa5\x5a\x01'
            assert binascii.crc_hqx(frame[2:-2], 0xffff) == int.from_bytes(frame[-2:], 'little')
            self.output.append(frame)
            if frame[3] == 1:
                command = struct.unpack('<IfffBBI', frame[6:-2])
                assert command[4] in (0, 1)
                self.commands.append(command)

    def close(self):
        os.close(self.master)
        os.close(self.slave)


@pytest.fixture
def bridge(request):
    rclpy.init()
    port = Port()
    ns = '/serial_test_' + str(os.getpid())
    node = rclpy.create_node('test', namespace=ns)
    binary = os.path.join(get_package_prefix('navigation_serial'), 'lib',
                          'navigation_serial', 'navigation_serial_node')
    overrides = request.param.split()
    process = subprocess.Popen([
        binary, '--ros-args', '-r', '__ns:=' + ns,
        '-p', 'port:=' + port.path, '-p', 'cmd_vel_topic:=cmd_vel',
        '-p', 'max_linear_speed:=0.3', '-p', 'max_angular_speed:=0.5',
        '-p', 'vel_timeout_ms:=150',
        *[arg for item in overrides for arg in ('-p', item)],
    ])
    try:
        yield node, port
    finally:
        process.send_signal(signal.SIGINT)
        process.wait(timeout=5)
        port.close()
        node.destroy_node()
        rclpy.shutdown()


def pump(node, port, duration, feedback=True):
    end = time.monotonic() + duration
    while time.monotonic() < end:
        port.poll(feedback)
        rclpy.spin_once(node, timeout_sec=0.005)
        time.sleep(0.005)


@pytest.mark.parametrize('bridge', ['receive_only:=true'], indirect=True)
def test_receive_only(bridge):
    node, port = bridge
    data = []
    node.create_subscription(ChassisStatus, 'navigation_serial/status', data.append, 10)
    pump(node, port, 1.6)
    assert len(data) > 10 and data[-1].gimbal_yaw == pytest.approx(0.27)
    assert node.count_subscribers('cmd_vel') == 0
    assert node.count_publishers('navigation_serial/tx_frame') == 0
    assert not port.output and not port.buffer


@pytest.mark.parametrize('bridge', ['guard_feedback:=true'], indirect=True)
def test_serial_monitor(bridge):
    """Compare the diagnostic output to bytes read on the PTY master."""
    node, port = bridge
    binary = os.path.join(get_package_prefix('navigation_serial'), 'lib',
                          'navigation_serial', 'serial_monitor')
    cmd = node.create_publisher(Twist, 'cmd_vel', 1)
    velocity = Twist()
    velocity.linear.x = 0.15
    port.status = 0x3d
    monitor = subprocess.Popen([
        binary, '--once', '--hex', '--ros-args', '-r', '__ns:=' + node.get_namespace(),
    ], stdout=subprocess.PIPE, text=True)
    try:
        end = time.monotonic() + 5.0
        while time.monotonic() < end and monitor.poll() is None:
            cmd.publish(velocity)
            pump(node, port, 0.04)
        output, _ = monitor.communicate(timeout=1)
        assert monitor.returncode == 0
        assert '请求 +0.150' in output
        assert 'IDLE +0.000 +0.000 +0.000 flags=0x00' in output
        assert 'status=61 error=0' in output
        assert bytes.fromhex(output.strip().split(' ms  ')[-1]) in port.output
        assert port.commands and all(c[4] == 0 for c in port.commands)
    finally:
        if monitor.poll() is None:
            monitor.terminate()
            monitor.wait(timeout=2)


@pytest.mark.parametrize('bridge', ['guard_feedback:=true'], indirect=True)
def test_control_and_cmd_timeout(bridge):
    node, port = bridge
    sent = []
    node.create_subscription(UInt8MultiArray, 'navigation_serial/tx_frame',
                             lambda msg: sent.append(bytes(msg.data)), qos_profile_sensor_data)
    cmd = node.create_publisher(Twist, 'cmd_vel', 1)
    velocity = Twist()
    velocity.linear.x, velocity.linear.y, velocity.angular.z = 0.6, -0.8, -1.0
    pump(node, port, 0.6)
    assert port.commands and all(c[4] == 0 for c in port.commands)
    assert not any(name.endswith('/set_estop') for name, _ in node.get_service_names_and_types()
                   if name.startswith(node.get_namespace() + '/'))
    cmd.publish(velocity)
    pump(node, port, 0.09)
    assert port.commands[-1][1:6] == pytest.approx((0.18, -0.24, -0.5, 1, 0))
    pump(node, port, 0.22)
    assert port.commands[-1][1:5] == (0, 0, 0, 0)
    for invalid in (float('nan'), float('inf')):
        cmd.publish(velocity)
        pump(node, port, 0.07)
        assert port.commands[-1][4] == 1
        bad = Twist()
        bad.linear.x = invalid
        cmd.publish(bad)
        pump(node, port, 0.07)
        assert port.commands[-1][1:5] == (0, 0, 0, 0)
    port.poll(False)
    assert {frame[22] for frame in sent} == {0, 1}
    assert set(sent).issubset(set(port.output))


@pytest.mark.parametrize('bridge', ['guard_feedback:=true'], indirect=True)
def test_feedback_recovery_requires_new_command(bridge):
    node, port = bridge
    cmd = node.create_publisher(Twist, 'cmd_vel', 1)
    velocity = Twist()
    velocity.linear.x = 0.1
    pump(node, port, 0.6)
    for fault in ('timeout', 'stop', 'gimbal', 'frozen', 'silent'):
        cmd.publish(velocity)
        pump(node, port, 0.07)
        assert port.commands[-1][4] == 1
        port.frozen = fault == 'frozen'
        port.status = {'timeout': 0x3b, 'stop': 0x3d, 'gimbal': 0x29}.get(fault, 0x39)
        pump(node, port, 0.25 if fault == 'silent' else 0.05, fault != 'silent')
        assert port.commands[-1][1:5] == (0, 0, 0, 0)
        cmd.publish(velocity)
        pump(node, port, 0.04, fault != 'silent')
        port.frozen = False
        port.status = 0x39
        pump(node, port, 0.06)
        assert port.commands[-1][1:5] == (0, 0, 0, 0)
    cmd.publish(velocity)
    pump(node, port, 0.07)
    assert port.commands[-1][4] == 1


@pytest.mark.parametrize('bridge', ['guard_feedback:=true max_odom_age_ms:=350'], indirect=True)
def test_odometry_recovery(bridge):
    node, port = bridge
    pub = node.create_publisher(Odometry, 'odometry', 1)
    cmd = node.create_publisher(Twist, 'cmd_vel', 1)
    pump(node, port, 0.6)

    def pose(age):
        msg = Odometry()
        msg.header.stamp = (node.get_clock().now() - rclpy.duration.Duration(seconds=age)).to_msg()
        msg.pose.pose.orientation.w = 1.
        pub.publish(msg)
        pump(node, port, 0.04)

    v = Twist()
    v.linear.x = 0.1
    for age in (0.8, -0.5):
        cmd.publish(v)
        pump(node, port, 0.04)
        assert port.commands[-1][4] == 0
        pose(0.)
        assert port.commands[-1][4] == 0
        cmd.publish(v)
        pump(node, port, 0.06)
        assert port.commands[-1][4] == 1
        pose(age)
        assert port.commands[-1][1:5] == (0, 0, 0, 0)
    pose(0.)
    for _ in range(7):
        cmd.publish(v)
        pump(node, port, 0.07)
    assert port.commands[-1][4] == 0
    pose(0.)
    assert port.commands[-1][4] == 0
    cmd.publish(v)
    pump(node, port, 0.07)
    assert port.commands[-1][4] == 1


@pytest.mark.parametrize('bridge', [
    'guard_feedback:=true link_timeout_ms:=250 reconnect_interval_ms:=100 vel_timeout_ms:=1500'
], indirect=True)
def test_reopen_discards_cached_velocity(bridge):
    node, port = bridge
    cmd = node.create_publisher(Twist, 'cmd_vel', 1)
    velocity = Twist()
    velocity.linear.y = 0.2
    pump(node, port, 0.6)
    cmd.publish(velocity)
    pump(node, port, 0.07)
    assert port.commands[-1][4] == 1
    pump(node, port, 0.29, False)
    cmd.publish(velocity)
    pump(node, port, 0.22)
    assert port.commands[-1][1:5] == (0, 0, 0, 0)
    cmd.publish(velocity)
    pump(node, port, 0.07)
    assert port.commands[-1][4] == 1
