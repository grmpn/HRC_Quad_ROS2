"""Encoder zero capture, tolerances and file persistence in one operator panel."""
import math
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from .calibration import CAPTURE_DEFAULTS
from .core import NAMES
from .gui import Panel


class CalibrationGUI(Panel):
    """Stage selected encoder zeros and save them to the chosen hardware YAML."""

    def __init__(self, node, root):
        super().__init__(node, root, 'Encoder calibration',
                         'Place the selected hips at mechanical zero, hold still, capture, then save.')
        file_frame = self.section('1   Hardware file')
        self.path = tk.StringVar(value=str(node.path))
        ttk.Entry(file_frame, textvariable=self.path, state='readonly').pack(side='left', fill='x', expand=True)
        ttk.Button(file_frame, text='Open YAML…', command=lambda: self.action(self.open_file)).pack(side='left', padx=(8, 0))
        ttk.Button(file_frame, text='Verify driver', command=lambda: self.action(self.verify)).pack(side='left', padx=(8, 0))

        capture = self.section('2   Capture tolerances  ·  joint-side units')
        self.tolerances = {}
        for column, (key, label) in enumerate((('velocity_threshold', 'Max speed (rad/s)'),
                                               ('position_tolerance', 'Max drift (rad)'),
                                               ('hold_time', 'Hold time (s)'))):
            ttk.Label(capture, text=label).grid(row=0, column=column * 2, sticky='w', padx=(0, 8))
            var = tk.StringVar(value=f'{node.capture_settings[key]:g}')
            self.tolerances[key] = var
            ttk.Entry(capture, textvariable=var, width=9).grid(row=0, column=column * 2 + 1, padx=(0, 22))
        ttk.Button(capture, text='Defaults', command=self.defaults).grid(row=0, column=6)
        ttk.Label(capture, text='Both speed and position drift must pass for the full hold time. Feedback timeout: 0.15 s.',
                  style='Muted.TLabel').grid(row=1, column=0, columnspan=7, sticky='w', pady=(10, 0))

        live = self.section('3   Select hips and capture zero')
        self.feedback = tk.StringVar(value='WAITING FOR ENCODER FEEDBACK')
        ttk.Label(live, textvariable=self.feedback, style='Status.TLabel').pack(anchor='w', pady=(0, 8))
        selection = ttk.Frame(live)
        selection.pack(fill='x', pady=(0, 10))
        self.selected = [tk.BooleanVar(value=True) for _ in NAMES]
        for name, var in zip(NAMES, self.selected):
            ttk.Checkbutton(selection, text=name, variable=var).pack(side='left', padx=(0, 24))
        columns = ('joint', 'id', 'direction', 'ratio', 'raw', 'angle', 'speed', 'offset')
        self.table = ttk.Treeview(live, columns=columns, show='headings', height=4, selectmode='none')
        for key, title, width in zip(columns,
                ('Hip', 'Motor ID', 'Sign', 'Ratio', 'Rotor (rad)', 'Joint (rad / °)', 'Speed (rad/s)', 'Staged zero (rad)'),
                (125, 70, 55, 65, 130, 180, 130, 145)):
            self.table.heading(key, text=title)
            self.table.column(key, width=width, anchor='center')
        for name in NAMES:
            self.table.insert('', 'end', iid=name)
        self.table.pack(fill='x')
        actions = ttk.Frame(live)
        actions.pack(fill='x', pady=(12, 0))
        self.capture_button = ttk.Button(actions, text='Capture selected zeros', style='Primary.TButton',
                                        command=lambda: self.action(self.capture))
        self.capture_button.pack(side='left')
        ttk.Button(actions, text='Select all', command=lambda: self.select(True)).pack(side='left', padx=8)
        ttk.Button(actions, text='Clear selection', command=lambda: self.select(False)).pack(side='left')

        save = self.section('4   Review and save')
        self.saved = tk.StringVar()
        ttk.Label(save, textvariable=self.saved, style='Status.TLabel').pack(anchor='w')
        ttk.Label(save, text='Saving changes encoder offsets only and retains a .bak. Restart the driver to apply saved zeros.',
                  style='Muted.TLabel').pack(anchor='w', pady=(6, 10))
        buttons = ttk.Frame(save)
        buttons.pack(fill='x')
        self.save_button = ttk.Button(buttons, text='Save offsets to YAML', style='Primary.TButton',
                                     command=lambda: self.action(self.save))
        self.save_button.pack(side='left')
        ttk.Button(buttons, text='Revert staged zeros', command=lambda: self.action(self.revert)).pack(side='left', padx=8)
        ttk.Label(self.body, text='Calibration driver: zero effort / zero gains. Support the legs; they are free to move.',
                  style='Muted.TLabel').pack(anchor='w')
        self.report('Open the same hardware YAML as the calibration driver. Capture verifies the driver before staging.')
        self.refresh()

    def select(self, enabled):
        for var in self.selected:
            var.set(enabled)

    def defaults(self):
        for key, value in CAPTURE_DEFAULTS.items():
            self.tolerances[key].set(f'{value:g}')
        self.report('Default tolerances restored. They take effect on the next capture.')

    def verify(self):
        self.node.verify_driver()
        return 'Driver verified: calibration mode and all hardware settings match.'

    def capture(self):
        values = {key: float(var.get()) for key, var in self.tolerances.items()}
        self.node.set_capture_settings(values)
        result = self.node.zero([i for i, var in enumerate(self.selected) if var.get()])
        self.refresh()
        return result + '. Review the staged values, then save.'

    def save(self):
        self.node.save()
        self.refresh()
        return f'Saved {self.node.path.name}. Restart the driver to apply the new offsets.'

    def revert(self):
        self.node.revert()
        self.refresh()
        return 'Restored the most recently saved offsets.'

    def discard_allowed(self):
        return not self.node.dirty or messagebox.askyesno(
            'Unsaved encoder zeros', 'Discard the staged offsets that have not been saved?', parent=self.root)

    def open_file(self):
        if not self.discard_allowed():
            return 'Kept staged offsets.'
        path = filedialog.askopenfilename(parent=self.root, title='Hardware YAML used by the calibration driver',
                                          initialdir=self.node.path.parent, filetypes=[('YAML', '*.yaml *.yml')])
        if path:
            self.node.load_config(Path(path))
            self.path.set(str(self.node.path))
            self.refresh()
            return 'Loaded hardware YAML. Capture will check it against the running driver.'
        return 'File selection cancelled.'

    def refresh(self):
        super().refresh()
        fresh = self.node.fresh()
        self.feedback.set('LIVE ENCODERS  ·  ready to check a zero capture' if fresh else 'STALE / WAITING FOR ENCODER FEEDBACK')
        self.capture_button.configure(state='normal' if fresh else 'disabled')
        self.save_button.configure(state='normal' if self.node.dirty else 'disabled')
        self.saved.set('UNSAVED ZEROS  ·  review staged values above' if self.node.dirty else 'No unsaved offsets')
        for i, name in enumerate(NAMES):
            config = self.node.config
            raw = angle = speed = '—'
            if fresh:
                rotor = self.node.samples[-1][1][i]
                q = config['directions'][i] * (rotor - self.node.offsets[i]) / config['gear_ratios'][i]
                raw, angle = f'{rotor:.6f}', f'{q:.5f} / {math.degrees(q):.2f}°'
                speed = f"{config['directions'][i] * self.node.samples[-1][2][i] / config['gear_ratios'][i]:.4f}"
            self.table.item(name, values=(name, config['motor_ids'][i], f"{config['directions'][i]:+g}",
                                          f"{config['gear_ratios'][i]:g}", raw, angle, speed, f'{self.node.offsets[i]:.6f}'))

    def close(self):
        if self.discard_allowed():
            super().close()
