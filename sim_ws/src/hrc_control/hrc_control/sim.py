"""MuJoCo backend with passive knees, spring tendons and guarded hip PD."""
from contextlib import nullcontext
from pathlib import Path
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from hrc_interfaces.msg import JointCommand
import mujoco
import numpy as np
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

from .common import COMMAND_QOS, StampGuard, Timing, backend_lock, freeze_parameters, load_limits, parameter, positive, spin_main
from .core import BackendGuard, NAMES


def load_model(fixed, timestep, effort):
    """Retain CAD dynamics; replace position servos with capped torque actuators."""
    directory = Path(get_package_share_directory('hrc_control')) / 'model'
    root = ET.parse(directory / 'quadruped.xml').getroot()
    for mesh in root.findall('asset/mesh'):
        path = Path(mesh.get('file'))
        if path.suffix.lower() == '.stl':
            path = Path(get_package_share_directory('body_full_assembly')) / 'meshes' / path.name
        else:
            path = directory / path
        mesh.set('file', str(path.resolve()))
    root.find('option').set('timestep', str(timestep))
    if fixed:
        body = root.find('worldbody/body')
        body.remove(body.find('joint[@name="root"]'))
    for motor in root.findall('actuator/*'):
        name, joint = motor.get('name'), motor.get('joint')
        motor.attrib.clear()
        motor.tag = 'motor'
        motor.attrib.update(name=name, joint=joint, ctrllimited='true',
                            ctrlrange=f'{-effort} {effort}', forcelimited='true',
                            forcerange=f'{-effort} {effort}')
    scene = ET.parse(directory / 'scene.xml').getroot()
    for child in scene.find('worldbody'):
        root.find('worldbody').append(child)
    root.append(scene.find('statistic'))
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))


class SimNode(Node):
    """Run 500 Hz physics and 250 Hz feedback on steady-clock timers."""

    def __init__(self):
        super().__init__('sim_node')
        self.ownership = backend_lock()
        self.limits = load_limits(self)
        rate = positive(self, 'physics_rate', 500.0)
        feedback_rate = positive(self, 'feedback_rate', 250.0)
        if feedback_rate > rate or abs(rate / feedback_rate - round(rate / feedback_rate)) > 1e-9:
            raise ValueError('physics_rate must be an integer multiple of feedback_rate')
        self.feedback_stride = round(rate / feedback_rate)
        self.guard = BackendGuard(self.limits, positive(self, 'command_timeout', 0.15))
        self.stamps = StampGuard(self, self.guard.timeout)
        self.fixed = parameter(self, 'fixed', True)
        self.model = load_model(self.fixed, 1 / rate, self.limits.effort)
        self.data = mujoco.MjData(self.model)
        self.names = NAMES + [f'Leg_{i}_Knee' for i in range(1, 5)]
        self.qids = [int(self.model.joint(name).qposadr[0]) for name in self.names]
        self.vids = [int(self.model.joint(name).dofadr[0]) for name in self.names]
        self.aids = [self.model.actuator(f'Leg_{i}_hip_motor').id for i in range(1, 5)]
        self.viewer = None
        if parameter(self, 'viewer', False):
            from mujoco import viewer
            self.viewer = viewer.launch_passive(self.model, self.data)
        self.counter, self.last_fault, self.last_view = 0, '', 0.0
        self.feedback_pub = self.create_publisher(JointState, '/joint_states', COMMAND_QOS)
        self.status_pub = self.create_publisher(DiagnosticArray, '/motor_status', 1)
        self.clock_pub = self.create_publisher(Clock, '/clock', 1)
        self.create_subscription(JointCommand, '/joint_commands_safe', self.on_command, COMMAND_QOS)
        self.timing = Timing(self, rate)
        self.create_timer(1 / rate, self.tick, clock=self.timing.clock)
        self.create_timer(0.1, self.publish_status, clock=self.timing.clock)
        freeze_parameters(self)
        self.get_logger().info(f'MuJoCo ready: fixed={self.fixed}, 4 hips, 4 passive knees, {self.model.ntendon} springs; DISABLED')

    def measured(self):
        return (self.data.qpos[self.qids[:4]].tolist(), self.data.qvel[self.vids[:4]].tolist(),
                self.data.actuator_force[self.aids].tolist())

    def on_command(self, msg):
        self.guard.receive(msg, time.monotonic(), self.stamps.check(msg.header.stamp),
                           self.limits.feedback_error(*self.measured()))

    def tick(self):
        dt = self.timing.tick()
        now = time.monotonic()
        error = self.limits.feedback_error(*self.measured())
        if self.guard.command and self.guard.command.enable and dt > self.guard.timeout:
            error = 'control loop watchdog'
        if self.count_publishers('/joint_states') > 1 or self.count_publishers('/joint_commands_safe') > 1:
            error = 'duplicate backend or safe command publisher'
        self.guard.enabled(now, error)
        q, dq, _ = self.measured()
        with self.viewer.lock() if self.viewer else nullcontext():
            self.data.ctrl[self.aids] = self.guard.torque(q, dq, now)
            mujoco.mj_step(self.model, self.data)
        if not np.all(np.isfinite(self.data.qpos)) or any(w.number for w in self.data.warning):
            self.guard.fault = 'MuJoCo numerical warning/non-finite state'
            self.data.ctrl[:] = 0
        stamp_ns = int(round(self.data.time * 1e9))
        clock_msg = Clock()
        clock_msg.clock.sec, clock_msg.clock.nanosec = divmod(stamp_ns, 1000000000)
        self.clock_pub.publish(clock_msg)
        self.counter += 1
        if self.counter % self.feedback_stride == 0:
            msg = JointState(name=self.names, position=self.data.qpos[self.qids].tolist(),
                             velocity=self.data.qvel[self.vids].tolist(),
                             effort=self.data.actuator_force[self.aids].tolist() + [0.0] * 4)
            msg.header.stamp = clock_msg.clock
            self.feedback_pub.publish(msg)
        if self.guard.fault != self.last_fault:
            self.last_fault = self.guard.fault
            self.publish_status()
        if self.viewer and now - self.last_view >= 1 / 30:
            if not self.viewer.is_running():
                raise KeyboardInterrupt
            self.viewer.sync()
            self.last_view = now

    def publish_status(self):
        enabled = self.guard.enabled(time.monotonic())
        status = DiagnosticStatus(name='hrc/backend', hardware_id='mujoco',
                                  level=DiagnosticStatus.ERROR if self.guard.fault else DiagnosticStatus.OK,
                                  message=self.guard.fault or ('enabled' if enabled else 'disabled'))
        status.values = [KeyValue(key='enabled', value=str(enabled).lower()),
                         KeyValue(key='backend', value='mujoco')]
        entries = [status]
        for i, name in enumerate(NAMES):
            entries.append(DiagnosticStatus(name='hrc/' + name, hardware_id='mujoco', level=status.level,
                           message=status.message, values=[KeyValue(key='temperature_c', value='not modeled'),
                           KeyValue(key='motor_error', value='0'),
                           KeyValue(key='effort_nm', value=str(self.data.actuator_force[self.aids[i]]))]))
        msg = DiagnosticArray(status=entries)
        # Match feedback's simulation epoch even before this node receives /clock.
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(int(round(self.data.time * 1e9)), 1000000000)
        self.status_pub.publish(msg)

    def destroy_node(self):
        self.data.ctrl[:] = 0
        if self.viewer:
            self.viewer.close()
        self.ownership.close()
        return super().destroy_node()


def main():
    spin_main(SimNode)
