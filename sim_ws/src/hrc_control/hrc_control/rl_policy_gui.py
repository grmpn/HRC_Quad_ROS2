"""Policy selection, forward velocity and explicit supervisor controls."""
import math
import time
import tkinter as tk
from tkinter import filedialog, ttk

from rclpy.parameter import Parameter
from std_msgs.msg import Float64
from std_srvs.srv import SetBool, Trigger

from .common import COMMAND_QOS
from .core import NAMES
from .gui import Panel
from .rl_policy import PRESETS


class RLPolicyGUI(Panel):
    """Publish a 20 Hz velocity stream while the operator panel is running."""

    def __init__(self, node, root):
        super().__init__(node, root, 'RL policy control',
                         'Load a policy, set a forward velocity, and arm explicitly to run all four hips.')
        self.forward_pub = node.create_publisher(Float64, '/policy/forward_command', COMMAND_QOS)
        self.reset_client = node.create_client(Trigger, '/controller/reset_fault')
        self.target = 0.0
        self.previous_state = node.state

        control = self.section('Supervisor')
        self.state = tk.StringVar(value='WAITING FOR SUPERVISOR')
        self.health = tk.StringVar()
        ttk.Label(control, textvariable=self.state, style='Status.TLabel').pack(anchor='w')
        row = ttk.Frame(control)
        row.pack(fill='x', pady=(10, 8))
        self.arm_button = ttk.Button(row, text='Arm policy', style='Primary.TButton',
                                     command=lambda: self.action(self.arm))
        self.arm_button.pack(side='left')
        ttk.Button(row, text='Disarm / release torque', style='Stop.TButton',
                   command=lambda: self.action(self.disarm)).pack(side='left', padx=8)
        ttk.Button(row, text='Reset fault', command=lambda: self.action(self.reset)).pack(side='left')
        ttk.Label(control, textvariable=self.health, style='Muted.TLabel').pack(anchor='w')

        model = self.section('Policy  ·  load while disabled')
        row = ttk.Frame(model)
        row.pack(fill='x')
        self.selection = tk.StringVar(value=node.get_parameter('policy').value)
        self.selector = ttk.Combobox(row, textvariable=self.selection, values=PRESETS,
                                     state='readonly', width=34)
        self.selector.pack(side='left')
        self.load_button = ttk.Button(row, text='Load selected policy',
                                      command=lambda: self.action(self.load_selected))
        self.load_button.pack(side='left', padx=8)
        self.browse_button = ttk.Button(row, text='Load ONNX file…', command=lambda: self.action(self.browse))
        self.browse_button.pack(side='left')
        ttk.Label(model, text='Initial: original trot   ·   Domain randomized: mild DR   ·   Aggressive: stronger DR',
                  style='Muted.TLabel').pack(anchor='w', pady=(9, 6))
        self.loaded = tk.StringVar()
        ttk.Label(model, textvariable=self.loaded, style='Status.TLabel', wraplength=1070).pack(anchor='w')
        self.contract = tk.StringVar()
        ttk.Label(model, textvariable=self.contract, style='Muted.TLabel').pack(anchor='w', pady=(5, 0))

        velocity = self.section('Forward velocity target')
        row = ttk.Frame(velocity)
        row.pack(fill='x')
        ttk.Label(row, text='Target (m/s)').pack(side='left', padx=(0, 10))
        self.speed = tk.StringVar(value='0.00')
        ttk.Spinbox(row, from_=-0.3, to=0.3, increment=0.01, textvariable=self.speed,
                    width=10, format='%.2f').pack(side='left')
        ttk.Button(row, text='Apply velocity', style='Primary.TButton',
                   command=lambda: self.action(self.apply_velocity)).pack(side='left', padx=8)
        ttk.Button(row, text='Zero velocity / stand', command=lambda: self.action(self.zero)).pack(side='left')
        self.applied = tk.StringVar()
        ttk.Label(row, textvariable=self.applied, style='Status.TLabel').pack(side='left', padx=16)
        ttk.Label(velocity, text='Range −0.30 to +0.30 m/s. Positive is nose-forward. Apply updates the running policy.',
                  style='Muted.TLabel').pack(anchor='w', pady=(10, 4))
        ttk.Label(velocity, text='Zero velocity requests learned standing with torque. Use Disarm to release torque.',
                  style='Muted.TLabel').pack(anchor='w')

        feedback = self.section('Live hip feedback  ·  joint-side units')
        self.feedback_status = tk.StringVar()
        ttk.Label(feedback, textvariable=self.feedback_status, style='Muted.TLabel').pack(anchor='w', pady=(0, 8))
        row = ttk.Frame(feedback)
        row.pack(fill='x')
        self.readings = []
        for name in NAMES:
            card = ttk.Frame(row)
            card.pack(side='left', fill='x', expand=True)
            ttk.Label(card, text=name, style='Status.TLabel').pack(anchor='w')
            var = tk.StringVar(value='Waiting for feedback')
            self.readings.append(var)
            ttk.Label(card, textvariable=var).pack(anchor='w', pady=(6, 0))
        ttk.Label(feedback, text=f'Kp {node.kp:g} N·m/rad  ·  Kd {node.kd:g} N·m·s/rad  ·  '
                  f'Torque limit {node.limits.effort:g} N·m  ·  Target slew {node.limits.position_slew:g} rad/s',
                  style='Muted.TLabel').pack(anchor='w', pady=(12, 0))
        self.report('Starts unarmed at zero velocity. Loading a policy never arms the motors.')
        self.heartbeat()
        self.refresh()

    def heartbeat(self):
        """Tie command freshness to the Tk event loop, including window shutdown."""
        if not self.closed:
            self.forward_pub.publish(Float64(data=self.target))
            self.root.after(50, self.heartbeat)

    def draft_speed(self):
        value = float(self.speed.get())
        if not math.isfinite(value) or abs(value) > 0.3:
            raise ValueError('Velocity must be finite and within [-0.30, +0.30] m/s')
        return value

    def apply_velocity(self):
        self.target = self.draft_speed()
        return f'Forward target applied: {self.target:+.2f} m/s.'

    def zero(self):
        self.target = 0.0
        self.speed.set('0.00')
        return 'Zero velocity applied. An armed policy still produces standing torque.'

    def load(self, selection, path=''):
        if self.pending:
            raise ValueError('Wait for the supervisor request before loading a policy')
        result = self.node.set_parameters_atomically([
            Parameter('policy', value=selection), Parameter('policy_path', value=path)])
        if not result.successful:
            raise ValueError(result.reason)
        self.zero()
        self.refresh()
        return 'Policy loaded and velocity reset to zero. Arm explicitly when ready.'

    def load_selected(self):
        return self.load(self.selection.get())

    def browse(self):
        self.node.require_disabled()
        if self.pending:
            raise ValueError('Wait for the supervisor request before opening the file dialog')
        path = filedialog.askopenfilename(parent=self.root, title='Load a compatible ONNX policy',
                                          filetypes=[('ONNX policy', '*.onnx')])
        if not path:
            return 'Policy selection cancelled.'
        # The modal dialog pauses ROS processing; require a fresh state before
        # applying the selected file on the next regular event-pump pass.
        self.root.after(100, lambda: self.action(lambda: self.load(self.selection.get(), path)))
        return 'Selected file; waiting for fresh supervisor state…'

    def arm(self):
        self.node.require_disabled()
        error = self.node.readiness()
        if error:
            raise ValueError(error)
        if self.draft_speed() != self.target:
            raise ValueError('Apply the edited velocity before arming')
        if self.selection.get() != self.node.get_parameter('policy').value:
            raise ValueError('Load the selected policy before arming')
        return self.request(self.node.enable_client, SetBool.Request(data=True), 'Arm policy')

    def disarm(self):
        self.zero()
        if self.pending:
            self.pending[0].cancel()
            self.pending = None
        self.node.stop('Operator requested disarm')
        return self.request(self.node.enable_client, SetBool.Request(data=False), 'Disarm')

    def reset(self):
        self.zero()
        return self.request(self.reset_client, Trigger.Request(), 'Reset fault')

    def refresh(self):
        super().refresh()
        node, now = self.node, time.monotonic()
        fresh = now - node.state_time < node.state_timeout
        if node.state != self.previous_state:
            if node.state != 'ARMED':
                self.zero()
            self.previous_state = node.state
        self.state.set(node.state if fresh else 'STALE / WAITING FOR SUPERVISOR')
        error = node.readiness()
        self.health.set(error or node.reason or 'Ready  ·  feedback and velocity stream are fresh')
        disabled = fresh and node.state == 'DISABLED' and not self.pending
        self.arm_button.configure(state='normal' if disabled and not error else 'disabled')
        for button in (self.load_button, self.browse_button):
            button.configure(state='normal' if disabled else 'disabled')
        self.selector.configure(state='readonly' if disabled else 'disabled')
        self.loaded.set('Loaded: ' + str(node.loaded_path))
        width = 67 if node.policy.gait_task else 65
        self.contract.set(f'{width} input values  ·  50 Hz  ·  '
                          + ('five feedback frames + gait clock' if width == 67 else 'five feedback frames'))
        self.applied.set(f'Applied: {self.target:+.2f} m/s')
        live = node.feedback is not None and now - node.feedback_time < node.feedback_timeout
        self.feedback_status.set('LIVE  ·  calibrated positions, velocities and measured torques' if live else 'STALE  ·  waiting for fresh hip feedback')
        for i, var in enumerate(self.readings):
            if live:
                q, dq, tau = (values[i] for values in node.feedback)
                var.set(f'{q:+.4f} rad  /  {math.degrees(q):+.1f}°\n{dq:+.3f} rad/s    {tau:+.3f} N·m')
            else:
                var.set('— rad  /  —°\n— rad/s    — N·m')

    def close(self):
        self.zero()
        self.node.disarm()
        self.node.destroy_publisher(self.forward_pub)
        super().close()
