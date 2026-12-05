"""Per-joint position and sinusoidal commissioning through the safety supervisor."""
import math
import time

from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .common import COMMAND_QOS, Timing, command, load_limits, parameter, positive
from .core import FIELDS, NAMES


JOINT_DEFAULTS = dict(enabled=False, position=0.0, amplitude=0.05, frequency=0.5, kp=0.0, kd=0.0)


def validate_settings(settings, limits):
    """Validate the entire candidate configuration before accepting any update."""
    if settings['mode'] not in ('idle', 'position', 'sinusoidal'):
        raise ValueError('mode must be idle, position or sinusoidal')
    if type(settings.get('broadcast_enabled', True)) is not bool:
        raise ValueError('broadcast_enabled must be boolean')
    for i, name in enumerate(NAMES):
        joint = {key: settings[f'{name}.{key}'] for key in JOINT_DEFAULTS}
        if type(joint['enabled']) is not bool:
            raise ValueError(f'{name}.enabled must be boolean')
        if not all(type(v) in (int, float) and math.isfinite(v)
                   for key, v in joint.items() if key != 'enabled'):
            raise ValueError(f'{name}: numeric parameters must be finite')
        if not 0 <= joint['kp'] <= limits.kp or not 0 <= joint['kd'] <= limits.kd:
            raise ValueError(f'{name}: gains outside limits')
        q, amplitude, frequency = (joint[key] for key in ('position', 'amplitude', 'frequency'))
        if not limits.lower[i] <= q <= limits.upper[i]:
            raise ValueError(f'{name}: position outside limits')
        if amplitude < 0 or frequency <= 0:
            raise ValueError(f'{name}: amplitude must be nonnegative and frequency positive')
        if settings['mode'] != 'sinusoidal':
            continue
        if q - amplitude < limits.lower[i] or q + amplitude > limits.upper[i]:
            raise ValueError(f'{name}: sinusoid exceeds joint range')
        omega = 2 * math.pi * frequency
        if not math.isfinite(omega) or omega * amplitude > min(limits.velocity, limits.position_slew):
            raise ValueError(f'{name}: sinusoid exceeds velocity/position slew')
        if omega * (omega * amplitude) > limits.velocity_slew:
            raise ValueError(f'{name}: sinusoid exceeds velocity slew')


def targets(settings, phases):
    """Generate zero effort/gains for idle and every unselected joint."""
    values = {key: [0.0] * 4 for key in FIELDS}
    for i, name in enumerate(NAMES):
        if settings['mode'] == 'idle' or not settings[f'{name}.enabled']:
            continue
        values['position'][i] = settings[f'{name}.position']
        for key in ('kp', 'kd'):
            values[key][i] = settings[f'{name}.{key}']
        if settings['mode'] == 'sinusoidal':
            a, f = (settings[f'{name}.{key}'] for key in ('amplitude', 'frequency'))
            values['position'][i] += a * math.sin(phases[i])
            values['velocity'][i] = a * 2 * math.pi * f * math.cos(phases[i])
    return values


class CommissioningNode(Node):
    """Allow live gains; require disabled supervision for motion setup changes."""

    def __init__(self):
        super().__init__('commissioning_node')
        self.gui = parameter(self, 'gui', True)
        self.limits = load_limits(self)
        self.settings = {'mode': parameter(self, 'mode', 'idle'),
                         'broadcast_enabled': parameter(self, 'broadcast_enabled', True)}
        for name in NAMES:
            for key, default in JOINT_DEFAULTS.items():
                full = f'{name}.{key}'
                self.settings[full] = parameter(self, full, default)
        validate_settings(self.settings, self.limits)
        self.state, self.state_time = '', -math.inf
        self.phases = [0.0] * 4
        self.pub = self.create_publisher(type(command(self)), '/joint_commands', COMMAND_QOS)
        self.enable_client = self.create_client(SetBool, '/controller/enable')
        self.create_subscription(String, '/controller/state', self.on_state, 1)
        rate = positive(self, 'rate', 50.0)
        self.timing = Timing(self, rate)
        self.create_timer(1 / rate, self.tick, clock=self.timing.clock)
        self.add_on_set_parameters_callback(self.validate_update)
        self.add_post_set_parameters_callback(self.apply_update)
        self.get_logger().info('Commissioning ready; idle/unselected joints request zero torque. Explicit arming required.')

    def on_state(self, msg):
        self.state, self.state_time = msg.data, time.monotonic()

    def validate_update(self, params):
        candidate = self.settings.copy()
        try:
            for p in params:
                if p.name not in candidate:
                    raise ValueError(f'{p.name} is startup-only')
                if p.value == candidate[p.name]:
                    continue
                if p.name == 'broadcast_enabled':
                    if p.value and (time.monotonic() - self.state_time > 0.3 or
                                    not (self.state == 'DISABLED' or self.state.startswith('FAULT:'))):
                        raise ValueError('Disarm and wait for fresh DISABLED/FAULT state before resuming broadcasts')
                    candidate[p.name] = p.value
                    continue
                live = p.name.endswith(('.kp', '.kd')) or (p.name == 'mode' and p.value == 'idle')
                if not live and (self.state != 'DISABLED' or time.monotonic() - self.state_time > 0.3):
                    raise ValueError('Disable /controller/enable and wait for DISABLED before changing motion setup')
                candidate[p.name] = p.value
            validate_settings(candidate, self.limits)
        except (ValueError, TypeError) as error:
            return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)

    def apply_update(self, params):
        was_broadcasting = self.settings['broadcast_enabled']
        for p in params:
            changed = self.settings[p.name] != p.value
            self.settings[p.name] = p.value
            if changed and not p.name.endswith(('.kp', '.kd')):
                self.phases = [0.0] * 4
        if was_broadcasting and not self.settings['broadcast_enabled']:
            self.stop_broadcasting()

    def stop_broadcasting(self):
        """Release torque once, request disarm, then stop raw command publication."""
        self.settings['broadcast_enabled'] = False
        self.phases = [0.0] * 4
        self.pub.publish(command(self, enable=True))
        if self.enable_client.service_is_ready():
            return self.enable_client.call_async(SetBool.Request(data=False))
        return None

    def tick(self):
        dt = min(self.timing.tick(), 0.04)
        if not self.settings['broadcast_enabled']:
            return
        if self.get_clock().now().nanoseconds <= 0:
            return
        armed = self.state == 'ARMED' and time.monotonic() - self.state_time < 0.3
        if armed and self.settings['mode'] == 'sinusoidal':
            for i, name in enumerate(NAMES):
                self.phases[i] = (self.phases[i] + 2 * math.pi * self.settings[f'{name}.frequency'] * dt) % (2 * math.pi)
        else:
            self.phases = [0.0] * 4
        values = targets(self.settings, self.phases)
        # A valid zero-gain request keeps idle reset/arming available to the supervisor.
        self.pub.publish(command(self, values, enable=True))


def main():
    import rclpy
    rclpy.init()
    node = None
    try:
        node = CommissioningNode()
        if node.gui:
            from .commissioning_gui import CommissioningGUI
            from .gui import run_gui
            run_gui(node, CommissioningGUI)
        else:
            rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                future = node.stop_broadcasting()
                if future is not None:
                    rclpy.spin_until_future_complete(node, future, timeout_sec=0.3)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
