#!/usr/bin/env python3
"""Check live simulator inputs and optionally exercise its drive interface."""
import argparse
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py import point_cloud2


EXPECTED_HZ = {'cloud': 10, 'imu': 200, 'truth': 50, 'wheel': 50, 'lio': 10}
MAX_GAP = 0.5  # Simulation seconds, including up to five LiDAR periods.


class Measurement:
    """Monitor required inputs over one common simulation-time window."""

    def __init__(self, required, cloud_hz=10.0):
        self.expected = dict(EXPECTED_HZ, cloud=cloud_hz, lio=cloud_hz)
        self.counts = dict.fromkeys(required, 0)
        self.last = {}
        self.start = None
        self.now = None
        self.errors = set()

    def record(self, key, value):
        if key not in self.counts:
            return
        if key in self.last:
            gap = value - self.last[key]
            if gap <= 0:
                self.errors.add(f'{key}: non-increasing timestamp')
            elif self.start is not None and gap > MAX_GAP:
                self.errors.add(f'{key}: sample gap exceeds {MAX_GAP} s')
        self.last[key] = value
        if self.start is not None:
            self.counts[key] += 1

    def advance(self, now):
        if self.start is None:
            if now <= 0 or len(self.last) != len(self.counts):
                return None
            self.start = now
        elif now < self.now:
            self.errors.add('Simulation clock moved backwards')
        self.now = now
        for key, value in self.last.items():
            if now - value > MAX_GAP:
                self.errors.add(f'{key}: stale for more than {MAX_GAP} s')
        return now - self.start

    def rates(self):
        elapsed = self.now - self.start if self.start is not None else 0.0
        rates = {}
        for key, count in self.counts.items():
            rate = count / elapsed if elapsed > 0 else 0.0
            rates[key] = round(rate, 2)
            expected = self.expected[key]
            if not expected * 0.7 < rate < expected * 1.3:
                self.errors.add(f'{key}: unexpected simulation-time rate {rate:.2f} Hz')
        return rates


def stamp(message):
    value = message.header.stamp
    return value.sec + value.nanosec * 1e-9


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--drive', action='store_true',
                        help='Drive only after simulated inputs arrive')
    parser.add_argument('--require-lio', action='store_true')
    parser.add_argument('--timeout', type=float, default=120.0, help='Wall-clock timeout')
    parser.add_argument('--cloud-hz', type=float, default=10.0,
                        help='Expected delivered LiDAR and LIO rate, including intentional losses')
    args = parser.parse_args()
    if not 0 < args.cloud_hz <= 10:
        parser.error('--cloud-hz must be in (0, 10]')
    rclpy.init()
    node = Node('check_sanehal_sim', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    required = ['cloud', 'imu', 'truth', 'wheel'] + (['lio'] if args.require_lio else [])
    measurement = Measurement(required, args.cloud_hz)
    latest = {}
    errors = []

    def callback(key):
        def receive(message):
            measurement.record(key, stamp(message))
            latest[key] = message
        return receive

    subscriptions = []
    for key, topic, kind in (
        ('cloud', '/lidar_points', PointCloud2), ('imu', '/lidar_imu', Imu),
        ('truth', '/sim/ground_truth', Odometry),
        ('wheel', '/sanehal_base_controller/odom', Odometry),
        ('lio', '/Odometry', Odometry),
    ):
        subscriptions.append(node.create_subscription(
            kind, topic, callback(key), qos_profile_sensor_data))
    publisher = node.create_publisher(TwistStamped, '/sanehal_base_controller/cmd_vel', 10)
    deadline = time.monotonic() + args.timeout
    start_position = None
    displacement = 0.0
    lio_start = None
    lio_displacement = None
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
            elapsed = measurement.advance(node.get_clock().now().nanoseconds * 1e-9)
            if measurement.errors:
                break
            if elapsed is None:
                continue
            if start_position is None:
                start_position = latest['truth'].pose.pose.position
                if 'lio' in latest:
                    lio_start = latest['lio'].pose.pose.position
            if args.drive:
                command = TwistStamped()
                command.header.stamp = node.get_clock().now().to_msg()
                # Still for 1 s, straight for 3 s, stopped for 1 s.
                command.twist.linear.x = 0.1 if 1.0 <= elapsed < 4.0 else 0.0
                publisher.publish(command)
            if elapsed >= 5.0:
                break
        else:
            errors.append('Timed out waiting for five simulated seconds and required topics')
        if 'cloud' in latest:
            message = latest['cloud']
            points = point_cloud2.read_points(message)
            if not len(points) or not np.all(points['t'] == 0):
                errors.append('Cloud must be nonempty and instantaneous (all t=0)')
            if message.header.frame_id != 'hesai_lidar':
                errors.append('Wrong LiDAR frame')
        if 'imu' in latest:
            message = latest['imu']
            acceleration = message.linear_acceleration
            magnitude = math.sqrt(sum(v * v for v in (
                acceleration.x, acceleration.y, acceleration.z)))
            if message.header.frame_id != 'imu_link' or not 9.0 < magnitude < 10.5:
                errors.append('IMU frame or stationary gravity is invalid')
        if start_position is not None:
            position = latest['truth'].pose.pose.position
            displacement = math.hypot(position.x - start_position.x, position.y - start_position.y)
            if args.drive and not 0.15 < displacement < 0.5:
                errors.append(f'Unexpected drive displacement: {displacement:.3f} m')
        if lio_start is not None:
            position = latest['lio'].pose.pose.position
            lio_displacement = math.hypot(position.x - lio_start.x, position.y - lio_start.y)
            if args.drive and abs(lio_displacement - displacement) > 0.10:
                errors.append('LIO and ground-truth displacement differ by more than 0.10 m')
        rates = measurement.rates()
        errors.extend(measurement.errors)
        for key in ('truth', 'wheel', 'lio'):
            if key in latest:
                position = latest[key].pose.pose.position
                if not all(math.isfinite(v) for v in (position.x, position.y, position.z)):
                    errors.append(f'{key}: nonfinite position')
        print(json.dumps({'rates_hz': rates, 'displacement_m': displacement,
                          'lio_displacement_m': lio_displacement,
                          'errors': sorted(set(errors))}, indent=2))
    except KeyboardInterrupt:
        errors.append('Interrupted')
    finally:
        if args.drive and measurement.start is not None and rclpy.ok():
            command = TwistStamped()
            command.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(command)
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(1 if errors else 0)


if __name__ == '__main__':
    main()
