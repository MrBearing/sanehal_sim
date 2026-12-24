"""Analyze completed runs offline, using only the initial rest for alignment."""
import argparse
import csv
from hashlib import sha256
import json
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.signal import find_peaks
from scipy.spatial.transform import Rotation

from course import drive
from pcd import load


def align(truth, lio, start, duration):
    """Match stamps to the nearest Gazebo sample, then fit one rigid transform."""
    for poses in (truth, lio):
        if not np.isfinite(poses).all() or (np.diff(poses[:, 0]) <= 0).any():
            raise ValueError('invalid poses or non-increasing stamps')
    lio = lio[(lio[:, 0] >= start) & (lio[:, 0] <= start + duration)]
    t = lio[:, 0] - start
    idx = np.searchsorted(truth[:, 0], lio[:, 0]).clip(1, len(truth) - 1)
    prev = lio[:, 0] - truth[idx - 1, 0] < truth[idx, 0] - lio[:, 0]
    ref = truth[idx - prev.astype(int)]
    if (len(t) < 2 or t[0] > 0.5 or t[-1] < duration - 0.5 or
            np.max(np.abs(lio[:, 0] - ref[:, 0])) > 0.030):
        raise ValueError('insufficient synchronized poses')
    initial = t < 2
    body = Rotation.from_quat(ref[:, 4:])
    imu = ref[:, 1:4] + body.apply([-0.080, 0, 0.250])
    attitude = Rotation.from_quat(lio[:, 4:])
    rotation = (body[initial] * attitude[initial].inv()).mean()
    xyz = rotation.apply(lio[:, 1:4])
    offset = (imu - xyz)[initial].mean(axis=0)
    return t, imu, xyz + offset, rotation, offset


def surface_errors(xyz, world):
    """Unsigned distance to the closest finite box surface of the test world."""
    nearest = np.full(len(xyz), np.inf)
    for model in ET.parse(world).findall('world/model'):
        pose = np.fromstring(model.findtext('pose'), sep=' ')
        half = np.fromstring(model.findtext('link/collision/geometry/box/size'), sep=' ') / 2
        local = Rotation.from_euler('xyz', pose[3:]).inv().apply(xyz - pose[:3])
        d = np.abs(local) - half
        dist = np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(axis=1), 0)
        nearest = np.minimum(nearest, np.abs(dist))
    return nearest


def walls(xyz):
    """Count walls with a second strong peak, excluding corners and the floor."""
    deviations = []
    split = 0
    for axis in (0, 1):
        for sign in (-1, 1):
            d = xyz[:, axis] * sign - 4.9
            mask = ((np.abs(d) < 0.4) & (np.abs(xyz[:, 1 - axis]) < 4.4)
                    & (xyz[:, 2] > 0.10) & (xyz[:, 2] < 1.9))
            if mask.sum() < 20:
                raise ValueError('insufficient wall coverage')
            deviations.append(np.abs(d[mask]))
            hist, _ = np.histogram(d[mask], bins=41, range=(-0.41, 0.41))
            peaks, _ = find_peaks(hist, distance=4, prominence=0.05 * hist.max())
            split += int(len(peaks) > 1)
    return np.percentile(np.concatenate(deviations), 95), split


def analyze(folder):
    info = json.loads((folder / 'run.json').read_text())
    if info['errors']:
        raise ValueError(f"{folder}: {info['errors']}")
    pcd = folder / 'map.pcd'
    if sha256(pcd.read_bytes()).hexdigest() != info['pcd_sha256']:
        raise ValueError(f'{pcd}: SHA-256 mismatch')
    truth, lio = [np.loadtxt(folder / name, delimiter=',') for name in ('truth.csv', 'lio.csv')]
    t, ref, estimate, rotation, offset = align(truth, lio, info['start'], info['duration'])
    delta = np.linalg.norm(estimate - ref, axis=1)
    xyz = rotation.apply(load(pcd)) + offset
    surface = surface_errors(xyz, folder / 'world.sdf')
    wall_p95, split = walls(xyz)
    resources = np.genfromtxt(folder / 'resources.csv', delimiter=',', names=True)
    last = resources[-1]
    steps = np.diff(resources['map_count'])
    payload = np.sum(steps * resources['bytes'][1:]) / last['sim_s']
    result = dict(run=folder.name, case=info['case'], seconds=info['duration'],
                  cloud_hz=info['rates']['cloud'], lio_hz=info['rates']['lio'], pairs=len(t),
                  rmse_mm=np.sqrt(np.mean(delta**2)) * 1000, max_mm=delta.max() * 1000,
                  end_mm=delta[-1] * 1000, truth_gap_mm=np.linalg.norm(ref[-1] - ref[0]) * 1000,
                  truth_dz_mm=np.ptp(ref[:, 2]) * 1000, points=len(xyz),
                  surface_p95_mm=np.percentile(surface, 95) * 1000,
                  outside_8cm_pct=100 * np.mean(surface > 0.08),
                  wall_p95_mm=wall_p95 * 1000, split_walls=split,
                  payload_MB_s=payload / 1e6, rtf=last['sim_s'] / last['wall_s'])
    for key in ('lio', 'rviz', 'voxel'):
        result[key + '_MiB'] = last[key + '_kib'] / 1024
    for i, key in enumerate(('forward_mm', 'turn_mm')):
        select = [drive(ti)[i] > 0 for ti in t]
        result[key] = '' if info['stationary'] else np.sqrt(np.mean(delta[select]**2)) * 1000
    return {k: round(v, 5) if isinstance(v, float) else v for k, v in result.items()}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', nargs='+', type=Path)
    args = parser.parse_args()
    rows = [analyze(folder) for folder in args.folders]
    writer = csv.DictWriter(sys.stdout, fieldnames=rows[0].keys(), lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
