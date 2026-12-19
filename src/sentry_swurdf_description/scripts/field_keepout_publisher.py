#!/usr/bin/env python3
"""Publish a virtual obstacle band around the raised center-control mat.

The RMUL 2027 field has a ~10 mm high center-control mat (x 4.5..7.5,
y 2.5..5.5).  Its 2-D occupancy map is free, but the simplified planar robot
collision box catches the mat edge and rolls.  These points are added as an
observation source to local/global costmaps so Nav2 keeps the chassis footprint
clear of the whole mat boundary.
"""
import struct

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


class FieldKeepoutPublisher(Node):
    def __init__(self):
        super().__init__('field_keepout_publisher')
        self.declare_parameter('topic', '/field_keepout/points')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('publish_rate', 2.0)
        self.declare_parameter('center_x_min', 4.5)
        self.declare_parameter('center_x_max', 7.5)
        self.declare_parameter('center_y_min', 2.5)
        self.declare_parameter('center_y_max', 5.5)
        self.declare_parameter('band_half_width', 0.10)
        self.declare_parameter('point_z', 0.10)
        self.declare_parameter('spacing', 0.05)
        # SLAM map frame starts at the robot spawn (0,0), while the static field
        # map is in field coordinates.  Subtract these offsets when publishing
        # into a spawn-origin SLAM map; leave 0 for field-coordinate maps.
        self.declare_parameter('map_offset_x', 0.0)
        self.declare_parameter('map_offset_y', 0.0)

        topic = self.get_parameter('topic').value
        self.frame_id = self.get_parameter('frame_id').value
        rate = max(0.2, float(self.get_parameter('publish_rate').value))
        self.points = self.build_ring_points()
        self.pub = self.create_publisher(PointCloud2, topic, 1)
        self.timer = self.create_timer(1.0 / rate, self.publish)
        self.publish()
        self.get_logger().info(
            f'field_keepout_publisher active: {len(self.points)} points on '
            f'center_control ring -> {topic} (frame={self.frame_id})'
        )

    def build_ring_points(self):
        x0 = float(self.get_parameter('center_x_min').value)
        x1 = float(self.get_parameter('center_x_max').value)
        y0 = float(self.get_parameter('center_y_min').value)
        y1 = float(self.get_parameter('center_y_max').value)
        w = float(self.get_parameter('band_half_width').value)
        z = float(self.get_parameter('point_z').value)
        step = max(0.02, float(self.get_parameter('spacing').value))

        xs = np.arange(x0 - w, x1 + w + 1e-9, step)
        ys = np.arange(y0, y1 + 1e-9, step)
        offs = np.arange(-w, w + 1e-9, step)
        pts = []
        # South and north horizontal edges
        for y_edge in (y0, y1):
            for oy in offs:
                for x in xs:
                    pts.append((x, y_edge + oy, z, 1.0))
        # West and east vertical edges
        for x_edge in (x0, x1):
            for ox in offs:
                for y in ys:
                    pts.append((x_edge + ox, y, z, 1.0))
        arr = np.array(pts, dtype=np.float32)
        arr[:, 0] -= float(self.get_parameter('map_offset_x').value)
        arr[:, 1] -= float(self.get_parameter('map_offset_y').value)
        return arr

    def publish(self):
        msg = PointCloud2()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.height = 1
        msg.width = int(self.points.shape[0])
        msg.is_bigendian = False
        msg.is_dense = True
        msg.point_step = 16
        msg.row_step = msg.point_step * msg.width
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        msg.data = self.points.tobytes()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = FieldKeepoutPublisher()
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
