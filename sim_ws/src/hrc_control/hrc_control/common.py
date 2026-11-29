"""Common ROS parameters, timestamps, diagnostics and backend ownership."""

from collections import deque
from dataclasses import fields
import fcntl
import math
import os
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from builtin_interfaces.msg import Time
from hrc_interfaces.msg import JointCommand
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from .core import FIELDS, Limits, NAMES

COMMAND_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)


def parameter(node, name, default):
    """Declare a startup parameter."""
    return node.declare_parameter(name, default).value


def load_limits(node):
    """Read and validate the shared limit parameters."""
    defaults = Limits()
    return Limits(**{f.name: parameter(node, 'limits.' + f.name, getattr(defaults, f.name))
                     for f in fields(Limits)})


def freeze_parameters(node):
    """Require a restart for parameter changes to keep arming/configuration atomic."""
    node.add_on_set_parameters_callback(lambda _: SetParametersResult(
        successful=False, reason='Parameters are startup-only; disable and restart with YAML'))


def positive(node, name, default):
    value = parameter(node, name, default)
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f'{name} must be finite and positive')
    return value


def command(node, values=None, enable=False, reset=False):
    """Make a complete command, with zero torque when disabled."""
    msg = JointCommand()
    # Wall-timer catch-up and service callbacks may share one /clock sample.
    # Distinguish their creation order by 1 ns without accepting replayed packets.
    stamp = max(node.get_clock().now().nanoseconds, getattr(node, '_command_stamp', -1) + 1)
    node._command_stamp = stamp
    sec, nanosec = divmod(stamp, 1000000000)
    msg.header.stamp = Time(sec=sec, nanosec=nanosec)
    msg.joint_names = NAMES
    if values:
        for key in FIELDS:
            setattr(msg, key, list(values[key]))
    msg.enable, msg.reset_fault = enable, reset
    return msg


class StampGuard:
    """Reject stale, future, zero and replayed source timestamps."""

    def __init__(self, node, max_age, allow_equal=False):
        self.node, self.max_age, self.last = node, max_age, -1
        self.allow_equal = allow_equal

    def check(self, stamp):
        ns = stamp.sec * 1000000000 + stamp.nanosec
        age = (self.node.get_clock().now().nanoseconds - ns) / 1e9
        if stamp.nanosec >= 1000000000 or ns <= 0 or age > self.max_age or age < -0.05:
            return f'invalid timestamp age {age:.4f}s'
        if ns < self.last or (ns == self.last and not self.allow_equal):
            return 'replayed timestamp'
        self.last = ns
        return ''


class Timing:
    """Report steady-clock loop intervals without claiming real-time scheduling."""

    def __init__(self, node, rate):
        self.node, self.rate = node, rate
        self.last = time.monotonic()
        self.samples = deque(maxlen=max(10, int(rate * 5)))
        self.publisher = node.create_publisher(DiagnosticArray, '/controller/timing', 10)
        self.clock = Clock(clock_type=ClockType.STEADY_TIME)
        node.create_timer(1.0, self.publish, clock=self.clock)

    def tick(self):
        now = time.monotonic()
        dt, self.last = now - self.last, now
        self.samples.append(dt)
        return dt

    def publish(self):
        if not self.samples:
            return
        mean = sum(self.samples) / len(self.samples)
        status = DiagnosticStatus(name='hrc/timing/' + self.node.get_name(), level=DiagnosticStatus.OK,
                                  message='steady-clock rolling 5 second measurements')
        status.values = [KeyValue(key=k, value=str(v)) for k, v in {
            'target_hz': self.rate, 'measured_hz': 1 / mean,
            'max_interval_ms': 1000 * max(self.samples),
            'late_intervals': sum(v > 1.5 / self.rate for v in self.samples),
            'samples': len(self.samples)}.items()]
        msg = DiagnosticArray(status=[status])
        msg.header.stamp = self.node.get_clock().now().to_msg()
        self.publisher.publish(msg)


def backend_lock():
    """Hold one backend per OS user and ROS domain on this host."""
    path = f'/tmp/hrc-backend-{os.getuid()}-{os.environ.get("ROS_DOMAIN_ID", "0")}.lock'
    handle = open(path, 'a')
    try:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        handle.close()
        raise RuntimeError('Another HRC backend already owns this ROS domain') from exc
    return handle


def spin_main(factory):
    """Spin a node and always run its safe shutdown hook."""
    import rclpy
    rclpy.init()
    node = None
    try:
        node = factory()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
