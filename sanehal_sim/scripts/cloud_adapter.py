#!/usr/bin/env python3
"""Convert instantaneous Gazebo clouds to FAST-LIO's Ouster point layout.

Every point was rendered at header.stamp: t=0 is intentional. This is NOT a
rotating scanner or an adapter for real JT16 timestamps.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2


FIELDS = [
    PointField(name=name, offset=offset, datatype=kind, count=1)
    for name, offset, kind in (
        ('x', 0, PointField.FLOAT32), ('y', 4, PointField.FLOAT32),
        ('z', 8, PointField.FLOAT32), ('intensity', 12, PointField.FLOAT32),
        ('t', 16, PointField.UINT32), ('reflectivity', 20, PointField.UINT16),
        ('ring', 22, PointField.UINT8), ('ambient', 24, PointField.UINT16),
        ('range', 28, PointField.UINT32),
    )
]
DTYPE = point_cloud2.dtype_from_fields(FIELDS, point_step=32)


def convert_cloud(cloud, range_sigma=0.0, rng=None):
    """Preserve stamp and derive channel from the configured -15..15 deg beams."""
    source = point_cloud2.read_points(cloud, field_names=['x', 'y', 'z'],
                                     skip_nans=False).reshape(-1)
    xyz = np.column_stack([source[name] for name in ('x', 'y', 'z')])
    radius = np.linalg.norm(xyz, axis=1)
    valid = np.isfinite(xyz).all(axis=1) & (radius >= 0.3) & (radius <= 30.0)
    xyz, radius = xyz[valid], radius[valid]
    if range_sigma:
        measured = radius + rng.normal(0, range_sigma, len(radius))
        xyz *= (measured / radius)[:, None]
        keep = (measured >= 0.3) & (measured <= 30.0)
        xyz, radius = xyz[keep], measured[keep]
    elevation = np.arctan2(xyz[:, 2], np.hypot(xyz[:, 0], xyz[:, 1]))
    channels = np.rint((elevation + np.pi / 12) / (np.pi / 90))
    if np.any((channels < 0) | (channels > 15)):
        raise ValueError('Cloud does not match the configured 16-beam +/-15 degree sensor')
    points = np.zeros(len(xyz), dtype=DTYPE)
    for index, name in enumerate(('x', 'y', 'z')):
        points[name] = xyz[:, index]
    points['ring'] = channels.astype(np.uint8)
    points['range'] = np.rint(radius * 1000).astype(np.uint32)
    result = point_cloud2.create_cloud(cloud.header, FIELDS, points, point_step=32)
    result.is_dense = True
    return result


class CloudAdapter(Node):
    def __init__(self):
        super().__init__('sim_cloud_adapter')
        self.sigma = self.declare_parameter('range_sigma', 0.0).value
        self.drop = self.declare_parameter('drop_every', 0).value
        if self.drop < 0 or self.drop == 1 or not 0 <= self.sigma <= 1:
            raise ValueError('drop_every must be zero or >=2, range_sigma must be 0..1 m')
        self.rng = np.random.default_rng(42)
        self.count = 0
        self.publisher = self.create_publisher(PointCloud2, '/lidar_points',
                                               qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/sim/lidar_points', self.on_cloud,
                                 qos_profile_sensor_data)
        self.get_logger().info('Instantaneous cloud mode: all point offsets t=0 ns')

    def on_cloud(self, cloud):
        self.count += 1
        if self.drop and self.count % self.drop == 0:
            return
        try:
            self.publisher.publish(convert_cloud(cloud, self.sigma, self.rng))
        except (ValueError, AssertionError) as error:
            self.get_logger().error(f'Rejected simulated cloud: {error}')


def main():
    rclpy.init()
    node = CloudAdapter()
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
