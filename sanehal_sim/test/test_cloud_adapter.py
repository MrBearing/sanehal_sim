"""Check the simulation/FAST-LIO boundary with actual ROS message helpers."""
import importlib.util
from pathlib import Path

import numpy as np
import pytest
from sensor_msgs.msg import PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

spec = importlib.util.spec_from_file_location(
    'cloud_adapter', Path(__file__).parents[1] / 'scripts' / 'cloud_adapter.py')
adapter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(adapter)


def cloud(points):
    header = Header(frame_id='hesai_lidar')
    header.stamp.sec = 12
    header.stamp.nanosec = 345000000
    fields = [PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
              for i, name in enumerate(('x', 'y', 'z'))]
    return point_cloud2.create_cloud(header, fields, points)


def test_all_beams_preserve_stamp_and_have_zero_time():
    angles = np.linspace(-np.pi / 12, np.pi / 12, 16)
    source = cloud(np.column_stack((2 * np.cos(angles), np.zeros(16), 2 * np.sin(angles))))
    output = adapter.convert_cloud(source)
    points = point_cloud2.read_points(output)
    assert output.header == source.header
    assert output.point_step == 32
    assert np.array_equal(points['ring'], np.arange(16))
    assert np.all(points['t'] == 0)
    assert np.all(points['range'] == 2000)
    assert np.allclose(points['x'], 2 * np.cos(angles))


def test_nonfinite_and_out_of_range_points_are_removed():
    source = cloud([(1., 0., 0.), (float('nan'), 0., 0.),
                    (float('inf'), 0., 0.), (0.1, 0., 0.), (31., 0., 0.)])
    output = adapter.convert_cloud(source)
    assert output.width == 1
    assert output.is_dense


def test_organized_cloud_and_empty_cloud():
    source = cloud([(1., 0., 0.)] * 4)
    source.height = 2
    source.width = 2
    source.row_step = source.width * source.point_step
    assert adapter.convert_cloud(source).width == 4
    assert adapter.convert_cloud(cloud([])).width == 0


def test_wrong_sensor_geometry_is_rejected():
    with pytest.raises(ValueError, match='16-beam'):
        adapter.convert_cloud(cloud([(1., 0., 1.)]))
