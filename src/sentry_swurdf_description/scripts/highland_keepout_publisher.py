#!/usr/bin/env python3
"""Publish the raised 20 cm highland deck as a solid costmap keepout.

The 3-D lidar sees the highland top, but 2-D slam_toolbox ray clearing lets
beams above the 20 cm deck mark its interior free.  The planner can then cut
across the highland and the planar chassis hits its vertical edge and rolls.
The official field geometry is known (x 2.5..4.5, y 3.0..7.06, z=0.20 m), so
publish that footprint as a solid obstacle cloud for the Nav2 costmaps only.
This is separate from center_control: the 1 cm center mat stays traversable.
"""
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


class HighlandKeepoutPublisher(Node):
    def __init__(self):
        super().__init__('highland_keepout_publisher')
        self.declare_parameter('topic', '/highland_keepout/points')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('publish_rate', 2.0)
        self.declare_parameter('x_min', 2.5)
        self.declare_parameter('x_max', 4.5)
        self.declare_parameter('y_min', 3.0)
        self.declare_parameter('y_max', 7.06)
        self.declare_parameter('point_z', 0.15)
        self.declare_parameter('spacing', 0.08)
        # SLAM map origin is the spawn; field maps use world coordinates.
        self.declare_parameter('map_offset_x', 0.0)
        self.declare_parameter('map_offset_y', 0.0)

        topic = self.get_parameter('topic').value
        self.frame_id = self.get_parameter('frame_id').value
        rate = max(0.2, float(self.get_parameter('publish_rate').value))
        self.points = self.build_points()
        self.pub = self.create_publisher(PointCloud2, topic, 1)
        self.timer = self.create_timer(1.0 / rate, self.publish)
        self.publish()
        self.get_logger().info(
            f'highland_keepout_publisher active: {len(self.points)} points '
            f'solid highland deck -> {topic} (frame={self.frame_id})'
        )

    def build_points(self):
        x0 = float(self.get_parameter('x_min').value)
        x1 = float(self.get_parameter('x_max').value)
        y0 = float(self.get_parameter('y_min').value)
        y1 = float(self.get_parameter('y_max').value)
        z = float(self.get_parameter('point_z').value)
        step = max(0.04, float(self.get_parameter('spacing').value))
        xs = np.arange(x0, x1 + 1e-9, step)
        ys = np.arange(y0, y1 + 1e-9, step)
        pts = [(x, y, z, 1.0) for x in xs for y in ys]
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
    node = HighlandKeepoutPublisher()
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
