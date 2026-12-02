"""Interactive zero capture from the driver's zero-command calibration mode."""
import argparse
from collections import deque
import math
import os
from pathlib import Path
import select
import sys
import tempfile
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter_client import AsyncParameterClient
from sensor_msgs.msg import JointState
import yaml

from .common import COMMAND_QOS, StampGuard
from .core import NAMES

CONFIG_KEYS = ('ports', 'motor_ids', 'directions', 'encoder_offsets', 'gear_ratios')


def selected_indices(words):
    """Accept all, hip numbers 1..4, or exact ROS hip names."""
    if words == ['all']:
        return list(range(4))
    if not words:
        raise ValueError('Specify all, joint names, or hip numbers 1..4')
    names = [f'Leg_{word}_Hip' if word in ('1', '2', '3', '4') else word for word in words]
    if any(name not in NAMES for name in names) or len(set(names)) != len(names):
        raise ValueError('Use distinct hip numbers 1..4 or Leg_1_Hip through Leg_4_Hip')
    return [NAMES.index(name) for name in names]


def replace_offsets(text, offsets):
    """Replace only the YAML offset sequence, preserving comments and other fields."""
    def child(node, key):
        return next(value for name, value in node.value if name.value == key)
    node = child(child(child(yaml.compose(text), 'motor_driver_node'), 'ros__parameters'), 'encoder_offsets')
    if not isinstance(node, yaml.SequenceNode):
        raise ValueError('encoder_offsets must be a YAML sequence')
    replacement = '[' + ', '.join(repr(float(value)) for value in offsets) + ']'
    if not node.flow_style:
        replacement += '\n' + ' ' * node.end_mark.column
    updated = text[:node.start_mark.index] + replacement + text[node.end_mark.index:]
    expected = yaml.safe_load(text)
    expected['motor_driver_node']['ros__parameters']['encoder_offsets'] = list(offsets)
    if yaml.safe_load(updated) != expected:
        raise ValueError('Cannot safely replace encoder_offsets in this YAML layout')
    return updated


def save_offsets(path, original, offsets):
    """Atomically save offsets, refuse concurrent edits, and retain an initial backup."""
    updated = replace_offsets(original, offsets)
    if path.read_text() != original:
        raise ValueError('Hardware YAML changed externally; quit and restart calibration')
    backup = path.with_name(path.name + '.bak')
    try:
        with backup.open('x') as handle:
            handle.write(original)
    except FileExistsError:
        pass
    fd, temporary = tempfile.mkstemp(prefix=path.name + '.', dir=path.parent)
    try:
        with os.fdopen(fd, 'w') as handle:
            os.fchmod(handle.fileno(), path.stat().st_mode & 0o777)
            handle.write(updated)
            handle.flush()
            os.fsync(handle.fileno())
        if path.read_text() != original:
            raise ValueError('Hardware YAML changed externally; not saved')
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)
    return updated


class CalibrationNode(Node):
    """Display joint estimates and stage zero offsets without commanding motion."""

    def __init__(self, path):
        super().__init__('calibration_node')
        self.path = path.expanduser().resolve(strict=True)
        self.original = self.path.read_text()
        self.config = yaml.safe_load(self.original)['motor_driver_node']['ros__parameters']
        for key in CONFIG_KEYS:
            if len(self.config[key]) != 4:
                raise ValueError(f'{key} must contain four entries')
        if any(s not in (-1, 1) for s in self.config['directions']) or any(
                not math.isfinite(r) or r <= 0 for r in self.config['gear_ratios']) or any(
                not math.isfinite(o) for o in self.config['encoder_offsets']):
            raise ValueError('Invalid directions, ratios or offsets')
        self.offsets = list(self.config['encoder_offsets'])
        self.samples = deque(maxlen=500)
        self.stamps = StampGuard(self, 0.15)
        self.dirty = False
        self.create_subscription(JointState, '/calibration/encoders', self.on_encoders, COMMAND_QOS)
        self.driver = AsyncParameterClient(self, '/motor_driver_node')

    def on_encoders(self, msg):
        if (list(msg.name) != NAMES or any(len(v) != 4 for v in (msg.position, msg.velocity)) or
                not all(math.isfinite(v) for values in (msg.position, msg.velocity) for v in values) or
                self.stamps.check(msg.header.stamp)):
            self.samples.clear()
            return
        self.samples.append((time.monotonic(), list(msg.position), list(msg.velocity)))

    def verify_driver(self):
        if not self.driver.wait_for_services(timeout_sec=2.0):
            raise ValueError('Start calibration.launch.py with the same hardware YAML first')
        keys = ['calibration_mode', *CONFIG_KEYS]
        future = self.driver.get_parameters(keys)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        if not future.done() or future.result() is None:
            raise ValueError('Driver parameters unavailable')
        values = future.result().values
        if len(values) != len(keys) or not values[0].bool_value:
            raise ValueError('Driver must be running with calibration_mode=true')
        actual = [list(values[1].string_array_value), list(values[2].integer_array_value),
                  *[list(v.double_array_value) for v in values[3:]]]
        if any(value != self.config[key] for key, value in zip(CONFIG_KEYS, actual)):
            raise ValueError('Driver mapping/offsets differ from this YAML; restart both with the same file')

    def fresh(self):
        return bool(self.samples and time.monotonic() - self.samples[-1][0] < 0.15 and
                    self.count_publishers('/calibration/encoders') == 1)

    def zero(self, indices):
        self.verify_driver()
        if not self.fresh():
            raise ValueError('No fresh valid encoder feedback from exactly one calibration driver')
        recent = [s for s in self.samples if s[0] >= self.samples[-1][0] - 0.6]
        if recent[-1][0] - recent[0][0] < 0.5 or any(
                b[0] - a[0] > 0.15 for a, b in zip(recent, recent[1:])):
            raise ValueError('Wait for at least 0.5 seconds of continuous feedback')
        for i in indices:
            ratio = self.config['gear_ratios'][i]
            if (max(abs(s[2][i]) / ratio for s in recent) > 0.02 or
                    (max(s[1][i] for s in recent) - min(s[1][i] for s in recent)) / ratio > 0.005):
                raise ValueError(f'{NAMES[i]} is moving; hold the zero pose still for 0.6 seconds')
        for i in indices:
            self.offsets[i] = self.samples[-1][1][i]
        self.dirty = True
        print('Staged zero for ' + ', '.join(NAMES[i] for i in indices) + '; type save to persist.', flush=True)

    def show(self):
        if not self.fresh():
            print('STALE / waiting for calibration encoder feedback', flush=True)
            return
        print('Joint        raw rotor(rad)  estimated joint(rad / deg)  offset(rad)', flush=True)
        for i, name in enumerate(NAMES):
            raw = self.samples[-1][1][i]
            q = self.config['directions'][i] * (raw - self.offsets[i]) / self.config['gear_ratios'][i]
            print(f'{name:12s} {raw:13.6f}  {q:10.5f} / {math.degrees(q):8.3f}  {self.offsets[i]:11.6f}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--hardware-config', type=Path, required=True)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = None
    try:
        node = CalibrationNode(args.hardware_config)
        node.verify_driver()
        print('Commands: zero 1 [2 3 4] | zero Leg_1_Hip [...] | zero all | show | save | quit\n'
              'Place the selected hips at mechanical zero and hold still before zero.\n'
              'Live estimates use staged offsets; the driver loads saved offsets on restart.', flush=True)
        next_display = 0.0
        pending = ''
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() >= next_display:
                node.show()
                next_display = time.monotonic() + 2.0
            # Read the descriptor directly so pasted/piped lines cannot hide in
            # TextIO buffering after select reports no more descriptor input.
            if '\n' not in pending:
                if not select.select([sys.stdin], [], [], 0)[0]:
                    continue
                chunk = os.read(sys.stdin.fileno(), 4096)
                if not chunk:
                    break
                pending += chunk.decode()
                if '\n' not in pending:
                    continue
            line, pending = pending.split('\n', 1)
            words = line.split()
            if not words:
                continue
            try:
                if words == ['quit']:
                    break
                if words[0] == 'zero':
                    node.zero(selected_indices(words[1:]))
                    node.show()
                elif words == ['show']:
                    node.show()
                elif words == ['save']:
                    if node.dirty:
                        node.original = save_offsets(node.path, node.original, node.offsets)
                        node.dirty = False
                        print(f'Saved {node.path}; restart the driver to apply.', flush=True)
                    else:
                        print('No staged changes.', flush=True)
                else:
                    raise ValueError('Use zero <joints|all>, show, save, or quit')
            except (ValueError, OSError) as error:
                print(f'Rejected: {error}', flush=True)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except (ValueError, KeyError, OSError, yaml.YAMLError) as error:
        raise SystemExit(f'Calibration failed: {error}') from error
    finally:
        if node is not None:
            if node.dirty:
                print('Unsaved staged offsets discarded.', flush=True)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
