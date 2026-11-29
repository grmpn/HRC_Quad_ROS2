"""ROS-independent trajectory, validation, and actuator safety rules."""

from dataclasses import dataclass, field
import math

NAMES = [f'Leg_{i}_Hip' for i in range(1, 5)]
FIELDS = ('position', 'velocity', 'effort', 'kp', 'kd')


def bounded(value, low, high):
    """Clamp a scalar to an inclusive interval."""
    return max(low, min(high, value))


@dataclass
class Limits:
    """Joint-side limits, shared by the supervisor and simulator."""

    lower: list = field(default_factory=lambda: [-1.570796327, -1.047197551, -1.570796327, -1.570796327])
    upper: list = field(default_factory=lambda: [1.047197551, 1.570796327, 1.047197551, 1.047197551])
    velocity: float = 4.0
    effort: float = 5.0
    kp: float = 30.0
    kd: float = 2.0
    position_slew: float = 2.0
    velocity_slew: float = 10.0
    effort_slew: float = 10.0
    kp_slew: float = 30.0
    kd_slew: float = 4.0
    feedback_velocity: float = 12.0
    position_margin: float = 0.15

    def __post_init__(self):
        if len(self.lower) != 4 or len(self.upper) != 4:
            raise ValueError('Exactly four joint limits required')
        for low, high in zip(self.lower, self.upper):
            if not math.isfinite(low) or not math.isfinite(high) or low >= high:
                raise ValueError('Invalid position interval')
        for key, value in vars(self).items():
            if key not in ('lower', 'upper') and (not math.isfinite(value) or value <= 0):
                raise ValueError(f'{key} must be finite and positive')

    def command_error(self, cmd):
        """Reject malformed, non-finite, or out-of-envelope commands."""
        if list(cmd.joint_names) != NAMES:
            return 'joint names/order mismatch'
        for key in FIELDS:
            values = getattr(cmd, key)
            if len(values) != 4 or not all(math.isfinite(v) for v in values):
                return f'invalid {key}'
        for i in range(4):
            if cmd.enable and not self.lower[i] <= cmd.position[i] <= self.upper[i]:
                return 'position limit'
            for key in ('velocity', 'effort', 'kp', 'kd'):
                value = getattr(cmd, key)[i]
                if abs(value) > getattr(self, key) or (key in ('kp', 'kd') and value < 0):
                    return f'{key} limit'
        if cmd.reset_fault and cmd.enable:
            return 'reset while enabled'
        if not cmd.enable and any(v != 0 for key in ('velocity', 'effort', 'kp', 'kd') for v in getattr(cmd, key)):
            return 'disabled command must have zero velocity, effort and gains'
        return ''

    def feedback_error(self, position, velocity, effort):
        """Check measured state, allowing a small compliant joint-stop margin."""
        if any(len(v) != 4 for v in (position, velocity, effort)):
            return 'missing hip feedback'
        if not all(math.isfinite(v) for values in (position, velocity, effort) for v in values):
            return 'non-finite feedback'
        for i in range(4):
            if not self.lower[i] - self.position_margin <= position[i] <= self.upper[i] + self.position_margin:
                return 'measured position limit'
            if abs(velocity[i]) > self.feedback_velocity:
                return 'measured velocity limit'
            if abs(effort[i]) > self.effort * 1.1:
                return 'measured effort limit'
        return ''

    def slew(self, previous, desired, dt):
        """Limit changes from measured position/zero gains when first armed."""
        return {key: [old + bounded(new - old, -getattr(self, key + '_slew') * dt,
                                   getattr(self, key + '_slew') * dt)
                      for old, new in zip(previous[key], getattr(desired, key))]
                for key in FIELDS}


class Gait:
    """Signed phase integration with continuous targets at direction changes."""

    def __init__(self, frequency, amplitude, phase_offsets, nominal, signs, limits):
        vectors = (amplitude, phase_offsets, nominal, signs)
        if not math.isfinite(frequency) or frequency <= 0:
            raise ValueError('frequency must be positive')
        if any(len(v) != 4 or not all(math.isfinite(x) for x in v) for v in vectors):
            raise ValueError('Gait vectors must contain four finite values')
        for i in range(4):
            if amplitude[i] < 0 or signs[i] not in (-1, 1):
                raise ValueError('Invalid amplitude or gait sign')
            if nominal[i] - amplitude[i] < limits.lower[i] or nominal[i] + amplitude[i] > limits.upper[i]:
                raise ValueError('Sinusoid exceeds joint range')
            if 2 * math.pi * frequency * amplitude[i] > min(limits.velocity, limits.position_slew):
                raise ValueError('Sinusoid exceeds velocity/slew limit')
        self.frequency, self.amplitude, self.offsets = frequency, amplitude, phase_offsets
        self.nominal, self.signs, self.phase = nominal, signs, 0.0

    def step(self, command, dt):
        """Zero input freezes phase; magnitude scales frequency, not body velocity."""
        omega = 2 * math.pi * self.frequency * bounded(command, -1.0, 1.0)
        self.phase = (self.phase + omega * dt) % (2 * math.pi)
        q = [n + s * a * math.sin(self.phase + p)
             for n, s, a, p in zip(self.nominal, self.signs, self.amplitude, self.offsets)]
        dq = [s * a * omega * math.cos(self.phase + p)
              for s, a, p in zip(self.signs, self.amplitude, self.offsets)]
        return q, dq


class BackendGuard:
    """Backend latch; only a fresh explicit disabled reset can clear a fault."""

    def __init__(self, limits, timeout=0.15):
        self.limits, self.timeout = limits, timeout
        self.command, self.received, self.fault = None, -math.inf, ''

    def receive(self, cmd, now, stamp_error='', feedback_error=''):
        error = self.limits.command_error(cmd) or stamp_error
        if error:
            self.fault = error
            self.command = None
            return
        self.command, self.received = cmd, now
        if cmd.reset_fault and not feedback_error:
            self.fault = ''

    def enabled(self, now, feedback_error=''):
        if feedback_error:
            self.fault = feedback_error
        if self.command is not None and self.command.enable and now - self.received > self.timeout:
            self.fault = 'safe command watchdog'
        return bool(self.command and self.command.enable and not self.fault)

    def torque(self, position, velocity, now):
        """Apply the total joint-side PD torque cap, including feedforward."""
        if not self.enabled(now):
            return [0.0] * 4
        c = self.command
        return [bounded(c.effort[i] + c.kp[i] * (c.position[i] - position[i]) +
                        c.kd[i] * (c.velocity[i] - velocity[i]), -self.limits.effort, self.limits.effort)
                for i in range(4)]
