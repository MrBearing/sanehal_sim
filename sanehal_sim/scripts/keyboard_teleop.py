#!/usr/bin/env python3
"""Keyboard drive for the simulated SANEHAL (run in an interactive terminal)."""
import argparse
import os
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


DIRECTIONS = {
    'w': (1, 0), 's': (-1, 0), 'a': (0, 1), 'd': (0, -1),
    'q': (1, 1), 'e': (1, -1), 'z': (-1, -1), 'c': (-1, 1),
}


class KeyCommand:
    """Wall-clock watchdog keeps stopping effective even when simulation pauses."""
    def __init__(self, timeout):
        self.timeout = timeout
        self.direction = (0, 0)
        self.last_key = float('-inf')

    def press(self, key, now):
        self.direction = DIRECTIONS.get(key.lower(), (0, 0))
        self.last_key = now

    def value(self, now):
        return self.direction if now - self.last_key < self.timeout else (0, 0)


def read_key(fd):
    # Read bytes directly so an escape sequence cannot get stuck in stdio buffering.
    key = os.read(fd, 1).decode('ascii', errors='ignore')
    if key != '\x1b':
        return key
    sequence = key
    for _ in range(2):
        if not select.select([fd], [], [], 0.02)[0]:
            break
        sequence += os.read(fd, 1).decode('ascii', errors='ignore')
    return {'\x1b[A': 'w', '\x1b[B': 's', '\x1b[C': 'd', '\x1b[D': 'a'}.get(sequence, ' ')


def positive(value):
    number = float(value)
    if not 0 < number <= 1.0:
        raise argparse.ArgumentTypeError('Use a value greater than 0 and at most 1.0')
    return number


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--speed', type=positive, default=0.15, help='Linear speed in m/s')
    parser.add_argument('--turn', type=positive, default=0.4, help='Angular speed in rad/s')
    parser.add_argument('--key-timeout', type=positive, default=0.6,
                        help='Stop after this many wall seconds without a repeated key')
    args = parser.parse_args()
    if not sys.stdin.isatty():
        parser.error('An interactive TTY is required; use scripts/sim/teleop.sh')
    rclpy.init()
    node = Node('sim_keyboard_teleop', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    publisher = node.create_publisher(TwistStamped, '/sanehal_base_controller/cmd_vel', 10)
    received = {}

    def receive(key):
        return lambda message: received.update({key: time.monotonic()})

    # Wait for simulation and LIO rather than driving during IMU initialization.
    subscriptions = [node.create_subscription(Odometry, topic, receive(key),
                                              qos_profile_sensor_data)
                     for key, topic in (('truth', '/sim/ground_truth'), ('lio', '/Odometry'))]
    command = KeyCommand(args.key_timeout)
    settings = termios.tcgetattr(sys.stdin)
    previous = None

    def publish(direction):
        message = TwistStamped()
        message.header.stamp = node.get_clock().now().to_msg()
        message.twist.linear.x = direction[0] * args.speed
        message.twist.angular.z = direction[1] * args.turn
        publisher.publish(message)

    print('SANEHAL simulation keyboard control\n'
          'Hold W/S or Up/Down: forward/back | A/D or Left/Right: turn\n'
          'Q/E: forward + turn | '
          'Z/C: reverse + turn | Space/X: stop | Ctrl-C: stop and exit\n'
          f'Speed: {args.speed:.2f} m/s, turn: {args.turn:.2f} rad/s\n'
          'Focus this terminal. Key repeat is required; releasing a key stops the robot.\n'
          'Waiting for simulated ground truth and FAST-LIO...', flush=True)
    try:
        tty.setraw(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            now = time.monotonic()
            ready = all(now - received.get(key, float('-inf')) < 2.0
                        for key in ('truth', 'lio'))
            if select.select([sys.stdin], [], [], 0.02)[0]:
                key = read_key(sys.stdin.fileno())
                if not key or key == '\x03':
                    break
                command.press(key if ready else ' ', now)
            direction = command.value(now) if ready else (0, 0)
            publish(direction)
            status = ('ready' if ready else 'waiting', direction)
            if status != previous:
                text = (f'READY  v={direction[0] * args.speed:+.2f} m/s '
                        f'w={direction[1] * args.turn:+.2f} rad/s') if ready else 'WAITING for simulation / LIO'
                print('\r' + text.ljust(76), end='', flush=True)
                previous = status
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        if rclpy.ok():
            publish((0, 0))
            rclpy.spin_once(node, timeout_sec=0.1)
            rclpy.shutdown()
        node.destroy_node()
        print('\nStopped.')


if __name__ == '__main__':
    main()
