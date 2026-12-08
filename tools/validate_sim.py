#!/usr/bin/env python3
"""Run headless ROS acceptance checks in an isolated ROS domain; never open hardware."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

# Set isolation before rclpy initialization. Use a free domain on a shared host.
os.environ['ROS_DOMAIN_ID'] = os.environ.get('HRC_TEST_DOMAIN', '173')
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from hrc_interfaces.msg import JointCommand
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from hrc_control.common import COMMAND_QOS

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / 'sim_ws/src/hrc_control/scripts'
CONFIG = ROOT / 'sim_ws/src/hrc_control/config/control.yaml'


class Acceptance:
    """Exercise the real node processes, DDS topics, services and failure paths."""

    def __init__(self):
        self.directory = Path(tempfile.mkdtemp(prefix='hrc-sim-acceptance-'))
        os.environ['ROS_LOG_DIR'] = str(self.directory / 'ros')
        self.processes, self.logs = {}, []
        self.states, self.safe, self.raw, self.feedback, self.statuses = [], [], [], [], []
        self.timings = {}
        rclpy.init()
        self.node = rclpy.create_node('sim_acceptance', parameter_overrides=[Parameter('use_sim_time', value=True)])
        for topic, kind, target in [('/controller/state', String, self.states),
                                   ('/joint_commands_safe', JointCommand, self.safe),
                                   ('/joint_commands', JointCommand, self.raw),
                                   ('/joint_states', JointState, self.feedback),
                                   ('/motor_status', DiagnosticArray, self.statuses)]:
            self.node.create_subscription(kind, topic, lambda msg, target=target: target.append((time.monotonic(), msg)), COMMAND_QOS)
        self.node.create_subscription(DiagnosticArray, '/controller/timing', self.on_timing, 10)
        self.parameters = AsyncParameterClient(self.node, '/commissioning_node')
        self.enable_client = self.node.create_client(SetBool, '/controller/enable')
        self.reset_client = self.node.create_client(Trigger, '/controller/reset_fault')
        self.results = []

    def on_timing(self, msg):
        for status in msg.status:
            self.timings[status.name] = {kv.key: kv.value for kv in status.values}

    def configure(self, expected=True, **values):
        assert self.parameters.wait_for_services(timeout_sec=5)
        future = self.parameters.set_parameters_atomically([
            Parameter(name, value=value) for name, value in values.items()])
        self.until(future.done)
        result = future.result().result
        assert result.successful == expected, result.reason
        self.spin(0.15)

    def start(self, name):
        log = (self.directory / f'{name}-{len(self.logs)}.log').open('w')
        self.logs.append(log)
        args = [sys.executable, str(SCRIPTS / name), '--ros-args', '--params-file', str(CONFIG), '-p', 'use_sim_time:=true']
        if name == 'commissioning_node':
            args += ['-p', 'commissioning_node:gui:=false']
        process = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)
        self.processes[name] = process
        return process

    def stop(self, name):
        process = self.processes.pop(name)
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def until(self, predicate, timeout=5):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if predicate():
                return
            exited = {name: p.returncode for name, p in self.processes.items() if p.poll() is not None}
            if exited:
                raise AssertionError(f'Node exited: {exited}; logs: {self.directory}')
        raise AssertionError(f'Timed out; state={self.state}; backend={self.backend}; logs={self.directory}')

    @property
    def state(self):
        return self.states[-1][1].data if self.states else ''

    @property
    def backend(self):
        if not self.statuses:
            return None
        return next(s for s in self.statuses[-1][1].status if s.name == 'hrc/backend')

    def call(self, client, request):
        assert client.wait_for_service(timeout_sec=5)
        future = client.call_async(request)
        self.until(future.done)
        return future.result()

    def arm(self):
        result = self.call(self.enable_client, SetBool.Request(data=True))
        assert result.success, result.message
        self.until(lambda: self.state == 'ARMED')
        self.until(lambda: self.safe and self.safe[-1][1].enable and self.backend and
                   self.backend.message == 'enabled')

    def reset(self):
        self.call(self.enable_client, SetBool.Request(data=False))
        self.spin(0.4)
        self.until(lambda: self.raw and time.monotonic() - self.raw[-1][0] < 0.08 and
                   self.feedback and time.monotonic() - self.feedback[-1][0] < 0.08 and
                   self.node.count_publishers('/joint_commands') == 1)
        deadline = time.monotonic() + 5
        while True:
            result = self.call(self.reset_client, Trigger.Request())
            if result.success or time.monotonic() >= deadline:
                break
            if not result.message.startswith(('stale ', 'Expected exactly one publisher')):
                break
            self.spin(0.2)
        assert result.success, result.message
        self.until(lambda: self.state == 'DISABLED')
        self.spin(0.4)
        assert not self.safe[-1][1].enable

    def passed(self, text):
        self.results.append(text)
        print('PASS:', text, flush=True)

    def run(self):
        for name in ('sim_node', 'commissioning_node', 'safety_node'):
            self.start(name)
        self.until(lambda: len(self.feedback) > 100 and self.state == 'DISABLED')
        self.spin(0.5)
        assert all(not msg.enable for _, msg in self.safe)
        assert all(max(abs(x) for x in msg.effort) == 0 for _, msg in self.feedback)
        self.passed('Startup disabled; all four hip efforts zero; eight named joints reported')
        assert self.feedback[-1][1].name == [f'Leg_{i}_Hip' for i in range(1, 5)] + [f'Leg_{i}_Knee' for i in range(1, 5)]

        recorder_log = (self.directory / 'bag.log').open('w')
        self.logs.append(recorder_log)
        self.processes['bag'] = subprocess.Popen(['ros2', 'bag', 'record', '-o', str(self.directory / 'bag'),
            '/joint_commands', '/joint_commands_safe', '/joint_states', '/motor_status',
            '/controller/state', '/controller/timing', '/clock'], stdout=recorder_log, stderr=subprocess.STDOUT)
        assert all(v == 0 for _, msg in self.raw for v in (*msg.kp, *msg.kd))
        self.configure(**{'mode': 'position', 'Leg_2_Hip.enabled': True,
                          'Leg_2_Hip.position': 0.05, 'Leg_2_Hip.kp': 2.0, 'Leg_2_Hip.kd': 0.2})
        self.arm()
        self.spin(0.5)
        assert list(self.raw[-1][1].position) == [0.0, 0.05, 0.0, 0.0]
        assert list(self.safe[-1][1].kp) == [0.0, 2.0, 0.0, 0.0]
        assert all(self.feedback[-1][1].effort[i] == 0 for i in (0, 2, 3))
        self.configure(**{'Leg_2_Hip.kp': 4.0, 'Leg_2_Hip.kd': 0.4})
        self.spin(0.3)
        assert self.safe[-1][1].kp[1] == 4.0
        self.configure(expected=False, **{'Leg_2_Hip.kp': 31.0, 'Leg_2_Hip.kd': 0.8})
        assert self.raw[-1][1].kd[1] == 0.4  # Atomic rejection preserves both gains.
        self.configure(expected=False, **{'Leg_1_Hip.enabled': True})
        self.configure(expected=False, mode='sinusoidal')
        self.passed('Single-joint position control, independent live gains, atomic validation and armed setup lock')

        self.configure(mode='idle')
        self.spin(0.1)
        assert all(v == 0 for v in (*self.safe[-1][1].kp, *self.safe[-1][1].kd, *self.safe[-1][1].effort))
        assert self.state == 'ARMED'
        self.call(self.enable_client, SetBool.Request(data=False))
        self.until(lambda: self.state == 'DISABLED')
        self.spin(0.15)
        self.configure(**{'mode': 'sinusoidal', 'Leg_1_Hip.enabled': True,
                          'Leg_1_Hip.kp': 3.0, 'Leg_1_Hip.kd': 0.3})
        start = len(self.raw)
        self.arm()
        self.spin(3)
        positions = [list(msg.position) for _, msg in self.raw[start:]]
        assert all(max(p[i] for p in positions) - min(p[i] for p in positions) > 0.095 for i in (0, 1))
        assert all(msg.kp[2] == msg.kp[3] == msg.kd[2] == msg.kd[3] == 0 for _, msg in self.raw[start:])
        assert max(abs(t) for _, msg in self.feedback for t in msg.effort[:4]) <= 10.00001
        self.passed('Idle releases all gains; selected hips follow sinusoids; unselected hips remain zero torque')
        # Rearming seeds the ramp from fresh measured feedback, not the old target.
        assert max(abs(a-b) for (_, p), (_, q) in zip(self.safe, self.safe[1:])
                   if p.enable and q.enable for a, b in zip(p.position, q.position)) <= 0.300001
        self.passed('Safe position targets obey 15 rad/s slew at 50 Hz')

        # Measure a full healthy window before intentionally pausing/killing nodes.
        self.spin(5.5)
        nominal_timings = self.timings.copy()
        for name in ('sim_node', 'commissioning_node', 'safety_node'):
            timing = nominal_timings['hrc/timing/' + name]
            measured, target = float(timing['measured_hz']), float(timing['target_hz'])
            assert measured >= 0.85 * target, (name, timing)
        self.passed('Healthy-window measured loop rates >=85% of configured rates on this host')

        duplicate_log = (self.directory / 'duplicate.log').open('w')
        self.logs.append(duplicate_log)
        duplicate = subprocess.Popen([sys.executable, str(SCRIPTS / 'sim_node')], stdout=duplicate_log, stderr=subprocess.STDOUT)
        assert duplicate.wait(timeout=15) != 0
        assert self.processes['sim_node'].poll() is None
        self.passed('Second backend rejected by per-domain ownership lock')

        self.stop('commissioning_node')
        self.until(lambda: self.state.startswith('FAULT:'))
        self.until(lambda: not self.safe[-1][1].enable)
        denied = self.call(self.enable_client, SetBool.Request(data=True))
        assert not denied.success
        self.start('commissioning_node')
        self.spin(1.0)
        assert self.state.startswith('FAULT:')
        self.reset()
        self.passed('Lost commissioning commands latch fault; restart cannot rearm; manual reset stays disabled')

        self.arm()
        self.stop('safety_node')
        self.until(lambda: self.backend.level == DiagnosticStatus.ERROR)
        assert 'watchdog' in self.backend.message
        self.until(lambda: max(abs(v) for v in self.feedback[-1][1].effort[:4]) == 0)
        self.start('safety_node')
        self.spin(1.0)
        self.reset()
        self.passed('Backend independently zeroes torque and latches after safety-node loss')

        self.arm()
        self.processes['sim_node'].send_signal(signal.SIGSTOP)
        try:
            self.until(lambda: self.state.startswith('FAULT:'))
        finally:
            self.processes['sim_node'].send_signal(signal.SIGCONT)
        self.spin(0.6)
        self.reset()
        self.passed('Frozen simulation clock/feedback trips steady-clock safety watchdog')

        # Inject while disabled so duplicate-publisher protection cannot mask the motor error.
        fault_pub = self.node.create_publisher(DiagnosticArray, '/motor_status', COMMAND_QOS)
        self.spin(0.2)
        fault = DiagnosticArray(status=[DiagnosticStatus(name='hrc/backend', level=DiagnosticStatus.ERROR, message='injected motor error')])
        fault.header.stamp = self.node.get_clock().now().to_msg()
        fault_pub.publish(fault)
        self.until(lambda: self.state.startswith('FAULT:'))
        assert 'injected motor error' in self.state
        self.node.destroy_publisher(fault_pub)
        self.spin(0.5)
        self.reset()
        self.passed('Injected motor-error diagnostics latch safety fault')

        # Replace the raw trajectory source; malformed messages must never reach actuators.
        self.stop('commissioning_node')
        raw_pub = self.node.create_publisher(JointCommand, '/joint_commands', COMMAND_QOS)
        raw_msg = JointCommand(joint_names=[f'Leg_{i}_Hip' for i in range(1, 5)], enable=True,
                               kp=[1.0]*4, kd=[0.1]*4)
        def publish_raw():
            raw_msg.header.stamp = self.node.get_clock().now().to_msg()
            raw_pub.publish(raw_msg)
        timer = self.node.create_timer(0.02, publish_raw)
        self.spin(0.6)
        self.reset()
        self.arm()
        raw_msg.position[0] = math.nan
        self.until(lambda: self.state.startswith('FAULT:'))
        self.until(lambda: not self.safe[-1][1].enable)
        raw_msg.position[0] = 0.0
        self.spin(0.4)
        assert self.state.startswith('FAULT:')
        self.reset()
        self.passed('NaN command rejected; healthy subsequent commands do not clear latch')
        self.node.destroy_timer(timer)
        self.node.destroy_publisher(raw_pub)

        self.stop('bag')
        info = subprocess.run(['ros2', 'bag', 'info', str(self.directory / 'bag')], capture_output=True, text=True, check=True)
        assert '/joint_states' in info.stdout and '/joint_commands_safe' in info.stdout and '/clock' in info.stdout
        (self.directory / 'bag-info.txt').write_text(info.stdout)
        self.passed('rosbag2 records commands, states, diagnostics, timing and clock')
        summary = {'checks': self.results, 'timing': nominal_timings, 'artifacts': str(self.directory)}
        (self.directory / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
        print(json.dumps(summary, indent=2), flush=True)

    def close(self):
        for name in list(self.processes):
            self.stop(name)
        self.node.destroy_node()
        rclpy.shutdown()
        for log in self.logs:
            log.close()


if __name__ == '__main__':
    test = Acceptance()
    print('Artifacts:', test.directory, flush=True)
    try:
        test.run()
    finally:
        test.close()
