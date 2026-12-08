"""Run a compatible no-IMU ONNX policy through the existing safety supervisor."""
import math
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from onnx_policy import MotorPolicy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from std_srvs.srv import SetBool

from .common import (COMMAND_QOS, StampGuard, Timing, command,
                     load_limits, parameter, positive)
from .core import FIELDS, NAMES

PRESETS = ('initial', 'domain_randomized', 'domain_randomized_aggressive')


def policy_path(selection, override):
    """Resolve installed presets or an arbitrary absolute ONNX path."""
    if override:
        path = Path(override).expanduser()
        if not path.is_absolute():
            raise ValueError('policy_path must be absolute')
    else:
        if selection not in PRESETS:
            raise ValueError('policy must be initial, domain_randomized, or domain_randomized_aggressive; '
                             'otherwise supply policy_path')
        path = Path(get_package_share_directory('hrc_control')) / 'policy' / f'{selection}.onnx'
    if not path.is_file():
        raise ValueError(f'Policy file does not exist: {path}')
    return path


class RLPolicyNode(Node):
    """Sample measured hips at 50 Hz; require fresh commands and explicit arming."""

    def __init__(self):
        super().__init__('rl_policy_node')
        self.gui = parameter(self, 'gui', True)
        self.limits = load_limits(self)
        path = policy_path(parameter(self, 'policy', 'domain_randomized'),
                           parameter(self, 'policy_path', ''))
        self.policy = MotorPolicy(path)
        self.loaded_path = path
        self.period = self.policy.contract['control_dt']
        self.kp = positive(self, 'kp', 30.0)
        self.kd = positive(self, 'kd', 1.0)
        if self.kp > self.limits.kp or self.kd > self.limits.kd:
            raise ValueError('Policy gains exceed configured limits')
        self.feedback_timeout = positive(self, 'feedback_timeout', 0.15)
        self.command_timeout = positive(self, 'forward_timeout', 0.3)
        self.state_timeout = positive(self, 'state_timeout', 0.35)
        self.max_gap = positive(self, 'history_timeout', 0.06)
        if self.max_gap <= self.period:
            raise ValueError('history_timeout must exceed the 20 ms policy period')
        self.feedback_stamp = StampGuard(self, self.feedback_timeout)
        self.feedback = None
        self.feedback_time = self.forward_time = self.state_time = -math.inf
        self.forward, self.state = 0.0, ''
        self.last_sample = self.last_tick = None
        self.last_wall = None
        self.blocked, self.reason = False, ''
        self.pub = self.create_publisher(type(command(self)), '/joint_commands', COMMAND_QOS)
        self.enable_client = self.create_client(SetBool, '/controller/enable')
        self.create_subscription(JointState, '/joint_states', self.on_feedback, COMMAND_QOS)
        self.create_subscription(Float64, '/policy/forward_command', self.on_forward, COMMAND_QOS)
        self.create_subscription(String, '/controller/state', self.on_state, 1)
        self.timing = Timing(self, 1 / self.period)
        # Sample in the backend's time domain, but watch pauses using steady time.
        self.create_timer(self.period, self.tick)
        self.create_timer(self.period, self.watchdog, clock=self.timing.clock)
        self.add_on_set_parameters_callback(self.configure)
        self.get_logger().info(f'Loaded {path}; set a forward target and explicitly arm to run')

    def require_disabled(self):
        """Keep policy replacement and file dialogs outside active control."""
        if self.state != 'DISABLED' or time.monotonic() - self.state_time >= self.state_timeout:
            raise ValueError('Disarm/reset and wait for fresh DISABLED state before loading a policy')

    def configure(self, parameters):
        """Validate a replacement completely before swapping the active actor."""
        try:
            if any(p.name not in ('policy', 'policy_path') or not isinstance(p.value, str)
                   for p in parameters):
                raise ValueError('Only policy and policy_path can change; other settings require a restart')
            self.require_disabled()
            values = {key: self.get_parameter(key).value for key in ('policy', 'policy_path')}
            values.update({p.name: p.value for p in parameters})
            path = policy_path(values['policy'], values['policy_path'])
            # Prevent supervisor arming during model validation. A slow load may
            # expire freshness; it must never resume a previously armed actor.
            self.stop('Validating replacement policy')
            candidate = MotorPolicy(path)
            self.require_disabled()
            self.policy, self.loaded_path = candidate, path
            self.clear_history()
            self.get_logger().info(f'Loaded {path}; explicit arming required')
            return SetParametersResult(successful=True)
        except Exception as error:
            return SetParametersResult(successful=False, reason=str(error))

    def disarm(self):
        """Release immediately and ask the supervisor to acknowledge disable."""
        self.stop('Disarm requested')
        if self.enable_client.service_is_ready():
            return self.enable_client.call_async(SetBool.Request(data=False))
        return None

    def clear_history(self):
        self.policy.reset()
        self.last_sample = self.last_tick = self.last_wall = None

    def on_state(self, msg):
        if msg.data != self.state:
            self.clear_history()
        self.state, self.state_time = msg.data, time.monotonic()
        if self.state == 'DISABLED' or self.state.startswith('FAULT:'):
            self.blocked = False

    def on_forward(self, msg):
        if not math.isfinite(msg.data) or abs(msg.data) > 0.3:
            self.forward_time = -math.inf
            self.stop('Forward command must be finite and within [-0.3, 0.3] m/s')
            return
        self.forward, self.forward_time = msg.data, time.monotonic()

    def on_feedback(self, msg):
        try:
            if len(set(msg.name)) != len(msg.name):
                raise ValueError('duplicate joint names')
            indices = [msg.name.index(name) for name in NAMES]
            values = [[float(vector[i]) for i in indices]
                      for vector in (msg.position, msg.velocity, msg.effort)]
            error = self.limits.feedback_error(*values) or self.feedback_stamp.check(msg.header.stamp)
            if error:
                raise ValueError(error)
        except (ValueError, IndexError) as error:
            self.feedback = None
            self.stop(f'Invalid hip feedback: {error}')
            return
        self.feedback, self.feedback_time = values, time.monotonic()

    def readiness(self):
        now = time.monotonic()
        for stamp, timeout, label in (
                (self.feedback_time, self.feedback_timeout, 'hip feedback'),
                (self.forward_time, self.command_timeout, 'forward command'),
                (self.state_time, self.state_timeout, 'supervisor state')):
            if now - stamp > timeout:
                return 'Waiting for fresh ' + label
        if self.feedback is None:
            return 'Waiting for valid hip feedback'
        age = (self.get_clock().now().nanoseconds - self.feedback_stamp.last) / 1e9
        if not -0.05 <= age <= self.feedback_timeout:
            return 'Feedback timestamp outside current clock window'
        if self.count_publishers('/policy/forward_command') != 1:
            return 'Expected exactly one forward command publisher'
        if self.state not in ('ARMED', 'DISABLED') and not self.state.startswith('FAULT:'):
            return 'Unknown supervisor state'
        if self.blocked:
            return 'Waiting for supervisor disarm after interruption'
        return ''

    def stop(self, reason):
        """Release torque and prevent resuming through a stale ARMED state."""
        self.clear_history()
        if self.state == 'ARMED':
            self.blocked = True
        if self.get_clock().now().nanoseconds > 0:
            self.pub.publish(command(self))
        if reason != self.reason:
            self.get_logger().warning(reason)
            self.reason = reason

    def watchdog(self):
        error = self.readiness()
        if self.last_wall is not None and time.monotonic() - self.last_wall > self.max_gap:
            error = 'Policy clock/loop stalled'
        if error:
            self.stop(error)

    def tick(self):
        self.timing.tick()
        stamp = self.get_clock().now().nanoseconds
        if stamp <= 0:
            return
        error = self.readiness()
        if error:
            self.stop(error)
            return
        if self.state != 'ARMED':
            self.clear_history()
            # Fresh zero-gain requests keep supervisor arming/reset available.
            self.pub.publish(command(self, enable=True))
            self.reason = ''
            return
        now = time.monotonic()
        if self.last_tick is not None and (not 0 < (stamp - self.last_tick) / 1e9 <= self.max_gap
                                          or now - self.last_wall > self.max_gap):
            self.stop('Policy sampling interrupted; history discarded')
            return
        if self.last_sample is not None and self.feedback_stamp.last <= self.last_sample:
            self.stop('No new hip feedback for policy tick')
            return
        try:
            targets = self.policy(*self.feedback, self.forward)
            values = {key: [0.0] * 4 for key in FIELDS}
            values.update(position=[float(v) for v in targets], kp=[self.kp] * 4, kd=[self.kd] * 4)
            msg = command(self, values, enable=True)
            error = self.limits.command_error(msg)
            if error:
                raise ValueError(error)
            # Discard a late result instead of issuing an old observation's action.
            if time.monotonic() - now > self.period:
                raise ValueError('inference exceeded 20 ms')
        except Exception as error:
            self.stop(f'Policy inference failed: {error}')
            return
        self.last_tick, self.last_wall, self.last_sample = stamp, now, self.feedback_stamp.last
        self.reason = ''
        self.pub.publish(msg)


def main():
    import rclpy
    rclpy.init()
    node = None
    try:
        node = RLPolicyNode()
        if node.gui:
            from .gui import run_gui
            from .rl_policy_gui import RLPolicyGUI
            run_gui(node, RLPolicyGUI)
        else:
            rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                future = node.disarm()
                if future is not None:
                    rclpy.spin_until_future_complete(node, future, timeout_sec=0.3)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
