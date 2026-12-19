#!/usr/bin/env python3
"""Passive smoke test for the default (unnamespaced) real robot bringup."""

import argparse
from collections import Counter
import math
import time

from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from tf2_ros import Buffer, TransformListener


def check(mode, timeout):
    node = rclpy.create_node('check_pb_terrain')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    latest = {}
    counts = Counter()
    grid_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    topics = {
        'registered_scan': PointCloud2, 'odometry': Odometry,
        'terrain_map': PointCloud2, 'terrain_map_ext': PointCloud2,
        'map': OccupancyGrid,
    }
    if mode != 'localization':
        topics['obstacle_scan'] = LaserScan
    if mode != 'mapping':
        topics['local_costmap/costmap'] = OccupancyGrid
        topics['global_costmap/costmap'] = OccupancyGrid

    def record(topic, msg):
        latest[topic] = msg
        counts[topic] += 1

    for topic, msg_type in topics.items():
        node.create_subscription(
            msg_type, topic, lambda msg, key=topic: record(key, msg),
            grid_qos if msg_type is OccupancyGrid else qos_profile_sensor_data)

    def grid_ready():
        if mode == 'mapping':
            return True
        # Before the first SLAM grid arrives Nav2 publishes a placeholder.
        grid = latest['map'].info
        costs = latest['global_costmap/costmap']
        return (grid.width == costs.info.width and grid.height == costs.info.height
                and grid.origin == costs.info.origin and 0 in costs.data)

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if (len(latest) == len(topics) and counts['terrain_map_ext'] >= 10 and grid_ready()
                and buffer.can_transform('map', 'base_footprint', rclpy.time.Time())
                and any(info.node_name in ('slam_toolbox', 'map_server')
                        for info in node.get_publishers_info_by_topic('map'))):
            break
    print('Received', dict(counts))
    assert not topics.keys() - latest.keys(), topics.keys() - latest.keys()
    assert grid_ready(), 'Global costmap has not adopted the occupancy grid'
    assert counts['terrain_map_ext'] >= 10
    sources = [info.node_name for info in node.get_publishers_info_by_topic('map')]
    print('Map publishers', sources)
    assert sources == ['map_server' if mode == 'localization' else 'slam_toolbox']
    for topic in ('registered_scan', 'odometry'):
        subscribers = {info.node_name for info in node.get_subscriptions_info_by_topic(topic)}
        assert {'terrain_analysis', 'terrain_analysis_ext'} <= subscribers, (topic, subscribers)
    if mode == 'mapping':
        assert node.count_publishers('cmd_vel') == 0
        assert node.count_publishers('navigation_serial/tx_frame') == 0
    for topic in ('terrain_map', 'terrain_map_ext'):
        cloud = latest[topic]
        assert cloud.header.frame_id == 'odom'
        heights = read_points(cloud, field_names=['intensity'])['intensity']
        obstacles = int(((heights >= 0.1) & (heights <= 2.0)).sum())
        print(topic, len(heights), 'points,', obstacles, 'obstacle returns')
        assert obstacles > 0
        subscribers = [info.node_name for info in node.get_subscriptions_info_by_topic(topic)]
        print('Subscribers', subscribers)
        if mode != 'mapping':
            assert ('local_costmap' if topic == 'terrain_map' else 'global_costmap') in subscribers
        if topic == 'terrain_map_ext' and mode != 'localization':
            assert 'pointcloud_to_laserscan' in subscribers
    if mode != 'localization':
        scan = latest['obstacle_scan']
        finite = sum(math.isfinite(r) and scan.range_min <= r <= scan.range_max for r in scan.ranges)
        print('Valid scan ranges', finite, '/', len(scan.ranges))
        assert scan.header.frame_id == 'base_footprint' and finite >= 20
    for topic, msg_type in topics.items():
        if msg_type is OccupancyGrid:
            grid = latest[topic]
            values = Counter(grid.data)
            print(topic, grid.info.width, grid.info.height, 'free', values[0],
                  'occupied', values[100], 'unknown', values[-1])
            if topic == 'map':
                assert grid.header.frame_id == 'map' and values[0] and values[100]
    for frame in ['camera_init', 'base_footprint']:
        print(frame, buffer.lookup_transform('map', frame, rclpy.time.Time()).transform)
    print('PASS', mode)
    node.destroy_node()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['mapping', 'navigation', 'localization'])
    parser.add_argument('--timeout', type=float, default=25.0)
    args = parser.parse_args()
    rclpy.init(args=[])
    try:
        check(args.mode, args.timeout)
    finally:
        rclpy.try_shutdown()
