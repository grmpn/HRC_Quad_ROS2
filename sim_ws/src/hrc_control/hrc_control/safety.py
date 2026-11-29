"""Explicit arming, latched faults and joint command supervision."""
import math
import time

from diagnostic_msgs.msg import DiagnosticArray
from hrc_interfaces.msg import JointCommand
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from .common import COMMAND_QOS, StampGuard, Timing, command, freeze_parameters, load_limits, positive, spin_main
from .core import FIELDS, NAMES


class SafetyNode(Node):
    """Gate all actuator commands using fresh commands, feedback and status."""

    def __init__(self):
        super().__init__('safety_node')
        self.limits = load_limits(self)
        self.command_timeout = positive(self, 'command_timeout', 0.15)
        self.feedback_timeout = positive(self, 'feedback_timeout', 0.15)
        self.status_timeout = positive(self, 'status_timeout', 0.35)
        self.cmd_stamp = StampGuard(self, self.command_timeout)
        self.feedback_stamp = StampGuard(self, self.feedback_timeout)
        self.status_stamp = StampGuard(self, self.status_timeout, allow_equal=True)
        self.desired = None
        self.position, self.velocity, self.effort = [], [], []
        self.command_time = self.feedback_time = self.status_time = -math.inf
        self.command_error = self.feedback_error = self.backend_error = ''
        self.fault, self.armed, self.reset_pending = '', False, False
        self.previous = None
        self.pub = self.create_publisher(JointCommand, '/joint_commands_safe', COMMAND_QOS)
        self.state_pub = self.create_publisher(String, '/controller/state', 1)
        self.create_subscription(JointCommand, '/joint_commands', self.on_command, COMMAND_QOS)
        self.create_subscription(JointState, '/joint_states', self.on_feedback, COMMAND_QOS)
        self.create_subscription(DiagnosticArray, '/motor_status', self.on_status, 1)
        self.create_service(SetBool, '/controller/enable', self.enable)
        self.create_service(Trigger, '/controller/reset_fault', self.reset)
        rate = positive(self, 'rate', 50.0)
        self.timing = Timing(self, rate)
        self.create_timer(1 / rate, self.tick, clock=self.timing.clock)
        self.create_timer(0.1, self.publish_state, clock=self.timing.clock)
        freeze_parameters(self)
        self.get_logger().info('DISABLED: explicit /controller/enable required')

    def trip(self, reason):
        if not self.fault:
            self.get_logger().error('FAULT: ' + reason)
            self.fault = reason
        self.armed, self.previous = False, None

    def on_command(self, msg):
        error = self.limits.command_error(msg) or self.cmd_stamp.check(msg.header.stamp)
        if msg.reset_fault:
            error = 'Raw controller may not request backend reset'
        self.command_error = error
        if error:
            self.trip('command: ' + error)
            return
        self.desired, self.command_time = msg, time.monotonic()

    def on_feedback(self, msg):
        try:
            if len(set(msg.name)) != len(msg.name):
                raise ValueError('duplicate joints')
            indices = [msg.name.index(name) for name in NAMES]
            q, dq, tau = ([float(values[i]) for i in indices]
                          for values in (msg.position, msg.velocity, msg.effort))
            error = self.limits.feedback_error(q, dq, tau) or self.feedback_stamp.check(msg.header.stamp)
        except (ValueError, IndexError):
            error = 'invalid/missing hip feedback'
        self.feedback_error = error
        if error:
            self.trip('feedback: ' + error)
            return
        self.position, self.velocity, self.effort = q, dq, tau
        self.feedback_time = time.monotonic()

    def on_status(self, msg):
        previous_stamp = self.status_stamp.last
        statuses = [s for s in msg.status if s.name == 'hrc/backend']
        if len(statuses) != 1:
            self.backend_error = 'missing/duplicate backend status'
        else:
            self.backend_error = self.status_stamp.check(msg.header.stamp)
            if statuses[0].level >= statuses[0].ERROR:
                self.backend_error = statuses[0].message or 'backend reported motor fault'
        if self.status_stamp.last > previous_stamp:
            self.status_time = time.monotonic()
        if self.backend_error and not self.reset_pending:
            self.trip(self.backend_error)

    def readiness(self, include_backend=True):
        now = time.monotonic()
        for stamp, timeout, label in ((self.command_time, self.command_timeout, 'command'),
                                     (self.feedback_time, self.feedback_timeout, 'feedback'),
                                     (self.status_time, self.status_timeout, 'motor status')):
            if now - stamp > timeout:
                return 'stale ' + label
        for error in (self.command_error, self.feedback_error):
            if error:
                return error
        if include_backend and self.backend_error:
            return self.backend_error
        for topic in ('/joint_commands', '/joint_commands_safe', '/joint_states', '/motor_status'):
            if self.count_publishers(topic) != 1:
                return 'Expected exactly one publisher: ' + topic
        if self.desired is None or not self.desired.enable:
            return 'controller not requesting motion'
        return ''

    def enable(self, request, response):
        if not request.data:
            self.armed, self.previous = False, None
            self.pub.publish(command(self))
            response.success, response.message = True, 'Disabled; zero torque requested'
        else:
            error = self.fault or ('Reset pending' if self.reset_pending else '') or self.readiness()
            if error:
                response.success, response.message = False, error
            elif self.armed:
                response.success, response.message = True, 'Already armed'
            else:
                self.previous = {key: self.position.copy() if key == 'position' else [0.0] * 4 for key in FIELDS}
                self.armed = True
                response.success, response.message = True, 'Armed with target/gain ramp from feedback'
        self.publish_state()
        return response

    def reset(self, request, response):
        error = 'Disable before resetting' if self.armed else self.readiness(include_backend=False)
        if error:
            response.success, response.message = False, error
        else:
            self.reset_pending, self.reset_start = True, time.monotonic()
            self.pub.publish(command(self, reset=True))
            response.success, response.message = True, 'Reset requested; wait for DISABLED, then arm explicitly'
        return response

    def publish_state(self):
        state = 'FAULT: ' + self.fault if self.fault else ('ARMED' if self.armed else 'DISABLED')
        self.state_pub.publish(String(data=state))

    def tick(self):
        dt = min(self.timing.tick(), 0.02)
        if self.get_clock().now().nanoseconds <= 0:
            return
        if self.reset_pending:
            # Wait for a new, healthy backend status after the reset request.
            if self.status_time > self.reset_start and not self.backend_error and not self.readiness():
                self.fault, self.reset_pending = '', False
                self.publish_state()
            elif time.monotonic() - self.reset_start > 1.0:
                self.reset_pending = False
                self.trip('backend reset failed: ' + (self.backend_error or self.readiness()))
        if self.armed:
            error = self.readiness()
            if error:
                self.trip(error)
        if self.armed:
            self.previous = self.limits.slew(self.previous, self.desired, dt)
            self.pub.publish(command(self, self.previous, enable=True))
        else:
            self.pub.publish(command(self, reset=self.reset_pending))


def main():
    spin_main(SafetyNode)
