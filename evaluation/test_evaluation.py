"""Offline regression tests with known transforms and synthetic map geometry."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from analyze import align, surface_errors, walls
from course import COURSE, FORWARD, SIDE, drive
from pcd import load, save
from world import make_world


def test_course():
    assert drive(0) == drive(COURSE - 1) == (0, 0)
    for leg in range(4):
        start = 2 + leg * SIDE
        assert drive(start + 0.1) == (0.15, 0)
        assert drive(start + FORWARD + 0.2) == (0, 0)
        assert drive(start + FORWARD + 1) == (0, 0.4)


def test_alignment_uses_initial_rest_only_and_rotates_imu_offset():
    t = np.arange(30) / 10
    body = Rotation.from_euler('z', np.maximum(t - 2, 0))
    truth = np.column_stack((t, np.zeros((len(t), 3)), body.as_quat()))
    rotation = Rotation.from_euler('xyz', [0.4, -0.6, 2])
    xyz = rotation.inv().apply(body.apply([-0.08, 0, 0.25]) - [1, 2, 3])
    xyz[-1, 0] += 0.5
    lio = np.column_stack((t + 0.005, xyz, (rotation.inv() * body).as_quat()))
    _, ref, estimate, _, _ = align(truth, lio, 0, 3)
    assert np.allclose(estimate[:-1], ref[:-1])
    assert np.linalg.norm(estimate[-1] - ref[-1]) == pytest.approx(0.5)
    lio[4, 0] += 0.04
    with pytest.raises(ValueError, match='synchronized'):
        align(truth, lio, 0, 3)


def test_pcd_roundtrip_and_truncation(tmp_path):
    path = tmp_path / 'map.pcd'
    points = np.array([[1, -2, 3]], dtype=np.float32)
    save(path, points)
    assert np.array_equal(load(path), points)
    path.write_bytes(path.read_bytes()[:-1])
    with pytest.raises(ValueError):
        load(path)


def test_second_wall_peak_and_finite_box_surface(tmp_path):
    path = tmp_path / 'world.sdf'
    path.write_text('<sdf><world/></sdf>')
    make_world(path, path, True)
    assert np.allclose(surface_errors(np.array([[0.2, 0.45, 0.]]), path), 0)
    assert surface_errors(np.array([[0.2, 3., 0.]]), path)[0] > 1
    xyz = np.repeat([[4.9, 0, 1], [-4.9, 0, 1], [0, 4.9, 1], [0, -4.9, 1]], 30, axis=0)
    assert walls(xyz)[1] == 0
    assert walls(np.vstack([xyz, [[4.7, 0, 1]] * 10]))[1] == 1
