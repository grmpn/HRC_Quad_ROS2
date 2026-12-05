"""Commissioning setup, feedback and supervisor controls in a Tk panel."""
import math
from dataclasses import fields
import time
import tkinter as tk
from tkinter import filedialog, ttk
from pathlib import Path

from diagnostic_msgs.msg import DiagnosticArray
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger
import yaml

from .common import COMMAND_QOS, StampGuard
from .commissioning import JOINT_DEFAULTS
from .core import NAMES
from .gui import Panel


class CommissioningGUI(Panel):
    """Apply atomic per-hip settings and show actual supervisor/broadcast state."""

    def __init__(self, node, root):
        super().__init__(node, root, 'Motor commissioning',
                         'Choose a mode, tune each hip, and arm explicitly when the setup is ready.')
        self.reset_client = node.create_client(Trigger, '/controller/reset_fault')
        self.feedback_time, self.backend_time = -math.inf, -math.inf
        self.readings, self.backend_message = None, ''
        self.feedback_guard = StampGuard(node, 0.15)
        self.backend_guard = StampGuard(node, 0.35, allow_equal=True)
        node.create_subscription(JointState, '/joint_states', self.on_feedback, COMMAND_QOS)
        node.create_subscription(DiagnosticArray, '/motor_status', self.on_status, 1)

        control = self.section('Supervisor & command stream')
        self.state = tk.StringVar(value='WAITING FOR SUPERVISOR')
        self.broadcast = tk.StringVar()
        ttk.Label(control, textvariable=self.state, style='Status.TLabel').grid(row=0, column=0, columnspan=3, sticky='w')
        ttk.Label(control, textvariable=self.broadcast, style='Status.TLabel').grid(row=0, column=3, columnspan=2, sticky='e')
        control.columnconfigure(2, weight=1)
        self.arm_button = ttk.Button(control, text='Arm motors', style='Primary.TButton', command=lambda: self.action(self.arm))
        self.arm_button.grid(row=1, column=0, sticky='w', pady=(12, 0))
        ttk.Button(control, text='Disarm', style='Stop.TButton', command=lambda: self.action(self.disarm)).grid(row=1, column=1, padx=8, pady=(12, 0))
        ttk.Button(control, text='Reset fault', command=lambda: self.action(self.reset)).grid(row=1, column=2, sticky='w', pady=(12, 0))
        ttk.Button(control, text='Idle / release', command=lambda: self.action(self.idle)).grid(row=1, column=3, padx=8, pady=(12, 0))
        self.broadcast_button = ttk.Button(control, command=lambda: self.action(self.toggle_broadcast))
        self.broadcast_button.grid(row=1, column=4, pady=(12, 0))
        ttk.Label(control, text='Broadcast OFF stops /joint_commands and requests disarm. Driver zero-torque packets continue.',
                  style='Muted.TLabel').grid(row=2, column=0, columnspan=5, sticky='w', pady=(10, 0))

        setup = self.section('Motion setup  ·  edit, then apply')
        mode_row = ttk.Frame(setup)
        mode_row.pack(fill='x', pady=(0, 10))
        ttk.Label(mode_row, text='Mode').pack(side='left', padx=(0, 8))
        self.mode = tk.StringVar(value=node.settings['mode'])
        ttk.Combobox(mode_row, textvariable=self.mode, values=('idle', 'position', 'sinusoidal'),
                     state='readonly', width=15).pack(side='left')
        self.applied = tk.StringVar()
        ttk.Label(mode_row, textvariable=self.applied, style='Muted.TLabel').pack(side='left', padx=16)
        grid = ttk.Frame(setup)
        grid.pack(fill='x')
        labels = ('Hip / selected', 'Position (rad)', 'Amplitude (rad)', 'Frequency (Hz)', 'Kp (N·m/rad)', 'Kd (N·m·s/rad)', 'Travel (rad)')
        for col, label in enumerate(labels):
            ttk.Label(grid, text=label).grid(row=0, column=col, sticky='w', padx=(0, 12), pady=(0, 8))
        self.fields = {}
        for i, name in enumerate(NAMES):
            for col, key in enumerate(JOINT_DEFAULTS):
                full = f'{name}.{key}'
                var = tk.BooleanVar(value=node.settings[full]) if key == 'enabled' else tk.StringVar(value=f'{node.settings[full]:g}')
                self.fields[full] = var
                if key == 'enabled':
                    widget = ttk.Checkbutton(grid, text=name, variable=var)
                else:
                    widget = ttk.Entry(grid, textvariable=var, width=12)
                widget.grid(row=i + 1, column=col, sticky='ew', padx=(0, 12), pady=4)
            ttk.Label(grid, text=f'{node.limits.lower[i]:.3f} … {node.limits.upper[i]:.3f}',
                      style='Muted.TLabel').grid(row=i + 1, column=6, sticky='w')
        buttons = ttk.Frame(setup)
        buttons.pack(fill='x', pady=(12, 8))
        self.apply_button = ttk.Button(buttons, text='Apply settings', style='Primary.TButton', command=lambda: self.action(self.apply))
        self.apply_button.pack(side='left')
        ttk.Button(buttons, text='Reload applied values', command=self.reload).pack(side='left', padx=8)
        ttk.Button(buttons, text='Export tuning YAML…', command=lambda: self.action(self.export)).pack(side='left')
        ttk.Label(setup, text='Disarm before changing mode, selection or waveform. Gains can be applied live. Idle releases every hip.',
                  style='Muted.TLabel').pack(anchor='w')
        ttk.Label(setup, text=f'Gain caps: Kp {node.limits.kp:g}, Kd {node.limits.kd:g}  ·  '
                  f'Effort cap: {node.limits.effort:g} N·m  ·  Target slew: {node.limits.position_slew:g} rad/s',
                  style='Muted.TLabel').pack(anchor='w', pady=(5, 0))

        feedback = self.section('Live joint feedback  ·  joint-side units')
        self.feedback_status = tk.StringVar()
        ttk.Label(feedback, textvariable=self.feedback_status, style='Muted.TLabel').pack(anchor='w', pady=(0, 8))
        self.reading_labels = []
        row = ttk.Frame(feedback)
        row.pack(fill='x')
        for name in NAMES:
            card = ttk.Frame(row)
            card.pack(side='left', fill='x', expand=True)
            ttk.Label(card, text=name, style='Status.TLabel').pack(anchor='w')
            var = tk.StringVar(value='Waiting for feedback')
            self.reading_labels.append(var)
            ttk.Label(card, textvariable=var).pack(anchor='w', pady=(6, 0))
        self.report('Settings are applied as one validated update. Broadcast ON does not arm the motors.')
        self.refresh()

    def on_feedback(self, msg):
        try:
            if len(set(msg.name)) != len(msg.name) or self.feedback_guard.check(msg.header.stamp):
                raise ValueError('Invalid feedback')
            indices = [msg.name.index(name) for name in NAMES]
            readings = [[values[i] for values in (msg.position, msg.velocity, msg.effort)] for i in indices]
            if not all(math.isfinite(v) for values in readings for v in values):
                raise ValueError('Invalid feedback')
            self.readings, self.feedback_time = readings, time.monotonic()
        except (ValueError, IndexError):
            self.readings = None

    def on_status(self, msg):
        statuses = [s for s in msg.status if s.name == 'hrc/backend']
        if len(statuses) == 1 and not self.backend_guard.check(msg.header.stamp):
            self.backend_message = statuses[0].message
            self.backend_time = time.monotonic()

    def update(self, values):
        result = self.node.set_parameters_atomically([Parameter(key, value=value) for key, value in values.items()])
        if not result.successful:
            raise ValueError(result.reason)

    def draft(self):
        values = {'mode': self.mode.get()}
        for key, var in self.fields.items():
            values[key] = var.get() if key.endswith('.enabled') else float(var.get())
        return values

    def apply(self):
        self.update(self.draft())
        self.refresh()
        return 'Settings applied. Arm explicitly after completing setup.'

    def reload(self):
        self.mode.set(self.node.settings['mode'])
        for key, var in self.fields.items():
            value = self.node.settings[key]
            var.set(value if key.endswith('.enabled') else f'{value:g}')
        self.report('Loaded the currently applied settings.')

    def idle(self):
        self.update({'mode': 'idle'})
        self.mode.set('idle')
        return 'Idle applied: selected and unselected hips request zero torque.'

    def arm(self):
        if not self.node.settings['broadcast_enabled']:
            raise ValueError('Resume broadcasting before arming')
        if any(value != self.node.settings[key] for key, value in self.draft().items()):
            raise ValueError('Apply settings or reload the applied values before arming')
        return self.request(self.node.enable_client, SetBool.Request(data=True), 'Arm')

    def disarm(self):
        # A stop must not wait behind another service action.
        if self.pending:
            self.pending[0].cancel()
            self.pending = None
        self.idle()
        return self.request(self.node.enable_client, SetBool.Request(data=False), 'Disarm')

    def reset(self):
        if not self.node.settings['broadcast_enabled']:
            raise ValueError('Resume broadcasting in idle before resetting a fault')
        return self.request(self.reset_client, Trigger.Request(), 'Reset fault')

    def toggle_broadcast(self):
        enabled = not self.node.settings['broadcast_enabled']
        values = {'broadcast_enabled': enabled}
        if not enabled:
            values['mode'] = 'idle'
            if self.pending:
                self.pending[0].cancel()
                self.pending = None
        self.update(values)
        if not enabled:
            self.mode.set('idle')
        self.refresh()
        return ('Broadcast ON. Reset any fault, configure, then arm explicitly.' if enabled else
                'Broadcast OFF. Disarm requested; check supervisor state above.')

    def export(self):
        if self.node.state == 'ARMED' or time.monotonic() - self.node.state_time >= 0.3:
            raise ValueError('Disarm and wait for fresh supervisor state before opening the export dialog')
        path = filedialog.asksaveasfilename(parent=self.root, title='Export applied tuning (starts idle and unselected)',
                                            defaultextension='.yaml', initialfile='commissioning.yaml',
                                            filetypes=[('YAML', '*.yaml')])
        if not path:
            return 'Export cancelled.'
        parameters = self.node.settings.copy()
        parameters.update(mode='idle', broadcast_enabled=True)
        for name in NAMES:
            parameters[f'{name}.enabled'] = False
        limits = {'limits.' + field.name: getattr(self.node.limits, field.name) for field in fields(self.node.limits)}
        Path(path).write_text(yaml.safe_dump({'/**': {'ros__parameters': limits},
                                            'commissioning_node': {'ros__parameters': parameters}}, sort_keys=False))
        return 'Exported applied tuning and limits. The file starts idle with all hips unselected.'

    def refresh(self):
        super().refresh()
        now = time.monotonic()
        fresh_state = now - self.node.state_time < 0.3
        self.state.set(self.node.state if fresh_state else 'STALE / WAITING FOR SUPERVISOR')
        enabled = self.node.settings['broadcast_enabled']
        self.broadcast.set('BROADCAST ON  ·  /joint_commands' if enabled else 'BROADCAST OFF  ·  no command stream')
        self.broadcast_button.configure(text='Stop broadcasting' if enabled else 'Resume broadcasting',
                                        style='Stop.TButton' if enabled else 'Primary.TButton')
        self.arm_button.configure(state='normal' if fresh_state and self.node.state == 'DISABLED' and enabled and not self.pending else 'disabled')
        selected = sum(self.node.settings[f'{name}.enabled'] for name in NAMES)
        self.applied.set(f"Applied: {self.node.settings['mode']}  ·  {selected}/4 hips selected")
        fresh = now - self.feedback_time < 0.15 and self.readings is not None
        backend = self.backend_message if now - self.backend_time < 0.35 else 'Waiting for motor status'
        self.feedback_status.set(('LIVE  ·  ' if fresh else 'STALE  ·  ') + backend)
        for i, var in enumerate(self.reading_labels):
            if fresh:
                q, dq, tau = self.readings[i]
                var.set(f'{q:+.4f} rad  /  {math.degrees(q):+.1f}°\n{dq:+.3f} rad/s    {tau:+.3f} N·m')
            else:
                var.set('— rad  /  —°\n— rad/s    — N·m')
