"""Check the display map independently of FAST-LIO."""
import importlib.util
from pathlib import Path

import numpy as np
import pytest

spec = importlib.util.spec_from_file_location(
    'voxel_map', Path(__file__).parents[1] / 'scripts' / 'voxel_map.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def test_revisiting_keeps_first_sample_and_refreshes_eviction_order():
    grid = module.VoxelMap(0.05, 2)
    first = grid.update(np.array([[-0.01, 0, 0], [0.01, 0, 0], [np.inf, 0, 0]]))
    assert first.shape == (2, 3)
    last = grid.update(np.array([[-0.03, 0, 0], [0.07, 0, 0]]))
    assert np.allclose(last, [[-0.01, 0, 0], [0.07, 0, 0]])
    assert grid.update(np.empty((0, 3))).shape == (2, 3)


@pytest.mark.parametrize('size,limit', [(0, 1), (np.nan, 1), (0.05, 0)])
def test_invalid_grid(size, limit):
    with pytest.raises(ValueError):
        module.VoxelMap(size, limit)
