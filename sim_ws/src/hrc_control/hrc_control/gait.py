"""Configurable four-hip sinusoidal trajectory source."""
import math
import time

from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from std_msgs.msg import String

from .common import COMMAND_QOS, StampGuard, Timing, command, freeze_parameters, load_limits, parameter, positive, spin_main
from .core import Gait


class GaitNode(Node):
    """Generate trajectories independently of the chosen backend."""

    def __init__(self):
        super().__init__('gait_test_node')
        limits = load_limits(self)
        self.gait = Gait(parameter(self, 'frequency', 1.5), parameter(self, 'amplitude', [0.12] * 4),
                         parameter(self, 'phase_offsets', [0.0, math.pi, 0.0, math.pi]),
                         parameter(self, 'nominal', [0.0] * 4), parameter(self, 'gait_signs', [1.0, -1.0, 1.0, 1.0]), limits)
        self.kp, self.kd = parameter(self, 'kp', 30.0), parameter(self, 'kd', 1.0)
        if not 0 <= self.kp <= limits.kp or not 0 <= self.kd <= limits.kd:
            raise ValueError('Gait gains outside limits')
        self.timeout = positive(self, 'input_timeout', 0.25)
        self.stamps = StampGuard(self, self.timeout)
        self.input, self.last_input, self.armed, self.last_state = 0.0, -math.inf, False, -math.inf
        self.pub = self.create_publisher(type(command(self)), '/joint_commands', COMMAND_QOS)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_input, COMMAND_QOS)
        self.create_subscription(String, '/controller/state', self.on_state, 1)
        rate = positive(self, 'rate', 50.0)
        self.timing = Timing(self, rate)
        self.create_timer(1 / rate, self.tick, clock=self.timing.clock)
        freeze_parameters(self)

    def on_state(self, msg):
        self.armed, self.last_state = msg.data == 'ARMED', time.monotonic()

    def on_input(self, msg):
        values = [msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z,
                  msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z]
        if self.stamps.check(msg.header.stamp) or not all(math.isfinite(x) for x in values):
            self.input = 0.0
            return
        self.input, self.last_input = max(-1.0, min(1.0, values[0])), time.monotonic()

    def tick(self):
        dt = min(self.timing.tick(), 0.04)
        if self.get_clock().now().nanoseconds <= 0:
            return
        now = time.monotonic()
        direction = self.input if self.armed and now - self.last_state < 0.3 and now - self.last_input < self.timeout else 0.0
        q, dq = self.gait.step(direction, dt)
        self.pub.publish(command(self, dict(position=q, velocity=dq, effort=[0.0] * 4,
                                            kp=[self.kp] * 4, kd=[self.kd] * 4), enable=True))


def main():
    spin_main(GaitNode)
