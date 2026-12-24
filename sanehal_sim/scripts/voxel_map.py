#!/usr/bin/env python3
"""Build a bounded visualization map from FAST-LIO's registered scans."""
from collections import OrderedDict

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class VoxelMap:
    """Keep the first observed point per cell and evict least recently seen cells."""

    def __init__(self, size, limit):
        if not np.isfinite(size) or size <= 0 or limit < 1:
            raise ValueError('voxel_size and max_voxels must be positive')
        self.size = size
        self.limit = limit
        self.cells = OrderedDict()

    def update(self, points):
        xyz = points[np.isfinite(points).all(axis=1)]
        keys = np.floor(xyz / self.size).astype(np.int64)
        for key, point in zip(map(tuple, keys.tolist()), xyz.tolist()):
            if key in self.cells:
                self.cells.move_to_end(key)
            else:
                if len(self.cells) == self.limit:
                    self.cells.popitem(last=False)
                self.cells[key] = point
        return np.asarray(list(self.cells.values()), dtype=np.float32).reshape(-1, 3)


class DisplayMap(Node):
    def __init__(self):
        super().__init__('display_map')
        self.grid = VoxelMap(self.declare_parameter('voxel_size', 0.05).value,
                             self.declare_parameter('max_voxels', 60000).value)
        self.pub = self.create_publisher(PointCloud2, '/Laser_map', 1)
        self.pending = None
        self.create_subscription(PointCloud2, '/cloud_registered', self.receive, 1)
        self.create_timer(1.0, self.publish)

    def receive(self, msg):
        if msg.header.frame_id == 'camera_init':
            self.pending = msg

    def publish(self):
        if self.pending is None:
            return
        msg, self.pending = self.pending, None
        xyz = point_cloud2.read_points_numpy(msg, field_names=['x', 'y', 'z'])
        points = self.grid.update(xyz.reshape(-1, 3))
        if len(points):
            self.pub.publish(point_cloud2.create_cloud_xyz32(msg.header, points))


def main():
    rclpy.init()
    node = DisplayMap()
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
