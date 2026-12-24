"""Collect synchronized simulation evidence inside the isolated evaluation container."""
import csv
import json
import math
import os
from pathlib import Path
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py import point_cloud2

from course import COURSE, drive
from pcd import save

OUT = Path('/results')


def rss():
    processes = {'fastlio_mapping': 0, 'rviz2': 0, 'voxel_map.py': 0}
    for path in Path('/proc').glob('[0-9]*/status'):
        try:
            lines = path.read_text().splitlines()
        except (OSError, ProcessLookupError):
            continue
        name = lines[0].split()[-1]
        if name.startswith('python'):
            try:
                if b'/voxel_map.py' in path.with_name('cmdline').read_bytes():
                    name = 'voxel_map.py'
            except OSError:
                continue
        if name in processes:
            for line in lines:
                if line.startswith('VmRSS:'):
                    processes[name] += int(line.split()[1])
    return list(processes.values())


def main():
    # Never start a drive test from a sourced hardware terminal.
    if (set(os.listdir('/sys/class/net')) != {'lo'} or
            os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST' or
            os.environ.get('ROS_DOMAIN_ID') != '101'):
        raise RuntimeError('Use the network-isolated evaluation runner')
    static = float(os.environ['STATIC_SECONDS'])
    if not math.isfinite(static) or static < 0:
        raise ValueError('stationary seconds must be finite and nonnegative')
    duration = static or COURSE
    rclpy.init()
    node = rclpy.create_node('record_sim', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    latest, counts = {}, {}
    poses = {'truth': [], 'lio': []}
    maps, samples, errors = [], [], []
    start = None
    publisher = node.create_publisher(TwistStamped, '/sanehal_base_controller/cmd_vel', 1)

    def command(v, w):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.angular.z = v, w
        publisher.publish(msg)

    def observe(key, msg):
        ts = msg.header.stamp
        t = ts.sec + ts.nanosec * 1e-9
        if key in latest and t <= latest[key]:
            errors.append(f'{key}: non-increasing stamp')
        latest[key] = t
        if key in poses:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            poses[key].append([t, p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        elif key == 'map':
            if msg.header.frame_id != 'camera_init':
                errors.append('unexpected map frame')
            maps[:] = [msg]
        if start is not None:
            counts[key] = counts.get(key, 0) + 1

    for key, topic, typ in (
        ('cloud', '/lidar_points', PointCloud2), ('imu', '/lidar_imu', Imu),
        ('truth', '/sim/ground_truth', Odometry), ('lio', '/Odometry', Odometry),
        ('map', '/Laser_map', PointCloud2),
    ):
        node.create_subscription(typ, topic, lambda msg, k=key: observe(k, msg),
                                 1 if key == 'map' else qos_profile_sensor_data)

    deadline = time.monotonic() + 120
    last_tick, next_cmd, next_sample = 0.0, 0.0, 0
    elapsed = 0.0
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
            now = node.get_clock().now().nanoseconds * 1e-9
            if now < last_tick:
                errors.append('clock reset')
            if now > last_tick:
                last_tick = now
                last_wall = time.monotonic()
            if errors:
                break
            if start is None:
                if now < 5 or len(latest) < 5 or not publisher.get_subscription_count():
                    continue
                if min(latest.values()) <= 0 or not maps[0].width:
                    continue
                start, wall = now, time.monotonic()
                deadline = wall + max(180, duration * 10)
            elapsed = now - start
            for key, t in latest.items():
                if now - t > (2.5 if key == 'map' else 0.5):
                    errors.append(f'{key}: stale at {elapsed:.2f} s')
            if time.monotonic() - last_wall > 5:
                errors.append('clock stalled')
            if errors:
                break
            if not static and elapsed >= next_cmd:
                command(*drive(elapsed))
                next_cmd = elapsed + 0.025
            if elapsed >= next_sample:
                msg = maps[0]
                row = [elapsed, time.monotonic() - wall, latest['map'], msg.width * msg.height,
                       len(msg.data), counts.get('map', 0), *rss()]
                samples.append(row)
                if next_sample % 10 == 0:
                    print('t=%.1f wall=%.1f points=%d RSS KiB=%s' %
                          (elapsed, row[1], row[3], row[-3:]), flush=True)
                next_sample += 1
            if elapsed >= duration:
                break
        else:
            errors.append('wall time exceeded')
    finally:
        if not static and start is not None and rclpy.ok():
            command(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if any(not row[6] or not row[7] for row in samples):
        errors.append('missing FAST-LIO or RViz process')
    if os.environ['CASE'] != 'legacy' and any(not row[8] for row in samples):
        errors.append('missing voxel map process')
    for name, rows in poses.items():
        np.savetxt(OUT / (name + '.csv'), rows, delimiter=',', header='stamp,x,y,z,qx,qy,qz,qw')
    with (OUT / 'resources.csv').open('w') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['sim_s', 'wall_s', 'map_stamp', 'points', 'bytes', 'map_count',
                         'lio_kib', 'rviz_kib', 'voxel_kib'])
        writer.writerows(samples)
    rates = {k: round(v / elapsed, 3) for k, v in counts.items()} if elapsed else {}
    hz = float(os.environ['CLOUD_HZ'])
    for k, expected in dict(cloud=hz, imu=200, lio=hz, truth=50, map=1).items():
        if not 0.7 * expected < rates.get(k, 0) < 1.3 * expected:
            errors.append(f'{k}: bad rate')
    info = dict(case=os.environ['CASE'], start=start, duration=elapsed, rates=rates,
                errors=sorted(set(errors)), stationary=bool(static), cloud_hz=hz)
    if maps and maps[0].width:
        msg = maps[0]
        info['map_stamp'] = latest['map']
        xyz = point_cloud2.read_points_numpy(msg, field_names=['x', 'y', 'z'])
        info['pcd_sha256'] = save(OUT / 'map.pcd', xyz)
    (OUT / 'run.json').write_text(json.dumps(info, indent=2) + '\n')
    print(info, flush=True)
    return bool(errors)


if __name__ == '__main__':
    raise SystemExit(main())
