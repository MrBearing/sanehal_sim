"""Exercise the simulator health checks without starting Gazebo."""
import importlib.util
from pathlib import Path

import pytest

spec = importlib.util.spec_from_file_location(
    'check_sim', Path(__file__).parents[1] / 'scripts' / 'check_sim.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def test_waits_for_clock_and_all_inputs_then_counts_only_the_window():
    monitor = module.Measurement(['lio', 'imu'])
    for i in range(201):
        monitor.record('imu', i / 200)
    assert monitor.advance(1.0) is None
    monitor.record('lio', 1.0)
    assert monitor.advance(0.0) is None
    assert monitor.advance(1.0) == 0
    for i in range(1, 1001):
        now = 1 + i / 200
        monitor.record('imu', now)
        if i % 20 == 0:
            monitor.record('lio', now)
        monitor.advance(now)
    assert monitor.rates() == {'lio': 10, 'imu': 200}
    assert not monitor.errors


def test_lio_stops_after_one_second():
    monitor = module.Measurement(['lio'])
    for i in range(11):
        monitor.record('lio', 1 + i / 10)
        monitor.advance(1 + i / 10)
    assert not monitor.errors
    monitor.advance(2.51)
    assert any('lio: stale' in error for error in monitor.errors)


def test_low_rate_without_long_gaps():
    monitor = module.Measurement(['cloud'])
    for i in range(26):
        monitor.record('cloud', 1 + i / 5)
        monitor.advance(1 + i / 5)
    assert not monitor.errors
    assert monitor.rates() == {'cloud': 5}
    assert monitor.errors


@pytest.mark.parametrize('stamp', [1.0, 0.9])
def test_repeated_or_reversed_stamp_does_not_divide_by_zero(stamp):
    monitor = module.Measurement(['wheel'])
    monitor.record('wheel', 1.0)
    monitor.advance(1.0)
    monitor.record('wheel', stamp)
    assert 'wheel: non-increasing timestamp' in monitor.errors
    assert monitor.rates() == {'wheel': 0}


def test_clock_reset_and_gap_even_if_delivery_resumes():
    monitor = module.Measurement(['truth'])
    monitor.record('truth', 1.0)
    monitor.advance(1.0)
    monitor.record('truth', 1.7)
    monitor.advance(1.7)
    assert any('sample gap' in error for error in monitor.errors)
    monitor.advance(0.0)
    assert 'Simulation clock moved backwards' in monitor.errors


@pytest.mark.parametrize('hz', [5, 8])
def test_adjusted_rate_applies_to_cloud_and_lio(hz):
    monitor = module.Measurement(['cloud', 'lio'], cloud_hz=hz)
    for i in range(hz * 5 + 1):
        now = 1 + i / hz
        for key in ('cloud', 'lio'):
            monitor.record(key, now)
        monitor.advance(now)
    assert monitor.rates() == {'cloud': hz, 'lio': hz}
    assert not monitor.errors
