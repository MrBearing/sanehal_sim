"""Open-loop square, durations in simulation seconds."""
import math

FORWARD = 0.8 / 0.15
SIDE = FORWARD + math.pi / 0.8 + 1.0
COURSE = 4.0 + SIDE * 4


def drive(t):
    """Repeat the original four open-loop commands in simulation time."""
    if 2 <= t < COURSE - 2:
        phase = (t - 2) % SIDE
        if phase < FORWARD:
            return 0.15, 0.0
        if FORWARD + 0.5 <= phase < SIDE - 0.5:
            return 0.0, 0.4
    return 0.0, 0.0
