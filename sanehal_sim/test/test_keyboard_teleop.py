"""Verify the terminal command watchdog and key-release behavior."""
import importlib.util
from pathlib import Path

spec = importlib.util.spec_from_file_location(
    'keyboard_teleop', Path(__file__).parents[1] / 'scripts' / 'keyboard_teleop.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def test_release_expires_and_repeat_refreshes():
    command = module.KeyCommand(0.6)
    assert command.value(0.0) == (0, 0)
    command.press('w', 1.0)
    assert command.value(1.5) == (1, 0)
    command.press('w', 1.5)
    assert command.value(2.0) == (1, 0)
    assert command.value(2.2) == (0, 0)


def test_stop_and_direction_change_do_not_retain_old_velocity():
    command = module.KeyCommand(0.6)
    command.press('q', 0.0)
    assert command.value(0.1) == (1, 1)
    command.press('D', 0.2)
    assert command.value(0.3) == (0, -1)
    command.press(' ', 0.4)
    assert command.value(0.5) == (0, 0)
    command.press('s', 0.6)
    command.press('x', 0.7)
    assert command.value(0.8) == (0, 0)
