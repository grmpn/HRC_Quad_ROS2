"""Shared Tk presentation and a bounded, single-thread ROS event pump."""
import time
import tkinter as tk
from tkinter import ttk

import rclpy


class Panel:
    """Common layout and inline action feedback for operator panels."""

    def __init__(self, node, root, title, subtitle):
        self.node, self.root = node, root
        root.title('HRC · ' + title)
        root.configure(background='#edf2f7')
        root.geometry(f'1180x{min(1000, root.winfo_screenheight() - 120)}+60+40')
        root.minsize(1080, 740)
        style = ttk.Style(root)
        style.theme_use('clam')
        style.configure('.', font=('DejaVu Sans', 10), background='#edf2f7', foreground='#172b45')
        style.configure('TFrame', background='#edf2f7')
        style.configure('TLabelframe', background='#edf2f7', bordercolor='#cbd5e1')
        style.configure('TLabelframe.Label', font=('DejaVu Sans', 11, 'bold'))
        style.configure('TButton', padding=(12, 8), background='#e1e8f0')
        style.configure('Primary.TButton', background='#155eaa', foreground='white')
        style.map('Primary.TButton', background=[('active', '#2376c5')])
        style.configure('Stop.TButton', background='#a52a37', foreground='white')
        style.map('Stop.TButton', background=[('active', '#be3544')])
        style.configure('TEntry', fieldbackground='white', padding=5)
        style.configure('Title.TLabel', font=('DejaVu Sans', 23, 'bold'))
        style.configure('Muted.TLabel', foreground='#52657a')
        style.configure('Status.TLabel', font=('DejaVu Sans', 11, 'bold'), foreground='#155eaa')
        style.configure('Treeview', rowheight=32, fieldbackground='white', background='white')
        style.configure('Treeview.Heading', font=('DejaVu Sans', 9, 'bold'), padding=(4, 8))
        self.message = tk.StringVar(value='Ready.')
        self.footer = ttk.Label(root, textvariable=self.message, padding=(22, 12), wraplength=1100)
        self.footer.pack(side='bottom', fill='x')
        viewport = ttk.Frame(root)
        viewport.pack(fill='both', expand=True)
        canvas = tk.Canvas(viewport, background='#edf2f7', highlightthickness=0)
        scrollbar = ttk.Scrollbar(viewport, orient='vertical', command=canvas.yview)
        scrollbar.pack(side='right', fill='y')
        canvas.pack(side='left', fill='both', expand=True)
        canvas.configure(yscrollcommand=scrollbar.set)
        self.body = ttk.Frame(canvas, padding=22)
        content = canvas.create_window(0, 0, anchor='nw', window=self.body)
        self.body.bind('<Configure>', lambda _: canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.bind('<Configure>', lambda event: canvas.itemconfigure(content, width=event.width))
        root.after(100, lambda: canvas.yview_moveto(0))
        root.bind('<Button-4>', lambda _: canvas.yview_scroll(-1, 'units'))
        root.bind('<Button-5>', lambda _: canvas.yview_scroll(1, 'units'))
        root.bind('<MouseWheel>', lambda event: canvas.yview_scroll(-int(event.delta / 120), 'units'))
        ttk.Label(self.body, text='HRC  /  FOUR-HIP CONTROL', style='Muted.TLabel').pack(anchor='w')
        ttk.Label(self.body, text=title, style='Title.TLabel').pack(anchor='w', pady=(5, 3))
        ttk.Label(self.body, text=subtitle, style='Muted.TLabel').pack(anchor='w', pady=(0, 16))
        self.pending = None
        self.last_refresh = 0.0
        self.closed = False
        root.protocol('WM_DELETE_WINDOW', self.close)

    def section(self, title):
        frame = ttk.LabelFrame(self.body, text=title, padding=12)
        frame.pack(fill='x', pady=(0, 12))
        return frame

    def action(self, callback):
        try:
            message = callback()
            self.report(message or 'Done.')
        except (ValueError, OSError, RuntimeError) as error:
            self.report(str(error), error=True)

    def report(self, text, error=False):
        self.message.set(('Rejected: ' if error else '') + text)
        self.footer.configure(foreground='#a52a37' if error else '#155eaa')

    def request(self, client, request, label):
        """Keep service calls asynchronous so stop controls stay responsive."""
        if self.pending:
            raise ValueError('Wait for the current supervisor request to finish')
        if not client.service_is_ready():
            raise ValueError('Supervisor service unavailable; check the control launch')
        self.pending = (client.call_async(request), time.monotonic(), label)
        return label + ' requested…'

    def refresh(self):
        if self.pending:
            future, started, label = self.pending
            if future.done():
                self.pending = None
                try:
                    response = future.result()
                    self.report(label + ': ' + response.message, error=not response.success)
                except Exception as error:
                    self.report(str(error), error=True)
            elif time.monotonic() - started > 2.0:
                future.cancel()
                self.pending = None
                self.report(label + ' response timed out; inspect supervisor state', error=True)

    def close(self):
        self.closed = True
        for callback in self.root.tk.call('after', 'info'):
            self.root.after_cancel(callback)
        self.root.destroy()


def run_gui(node, panel_type):
    """Service ROS and Tk on one thread, leaving no background executor on exit."""
    root = tk.Tk()
    panel = panel_type(node, root)

    def pump():
        if not rclpy.ok():
            panel.close()
            return
        # Drain ready feedback without starving the Tk event loop.
        try:
            for _ in range(16):
                rclpy.spin_once(node, timeout_sec=0.0)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            # Tk catches callback exceptions, so exit through the panel instead
            # of leaving a window open with its ROS event pump stopped.
            panel.close()
            return
        if time.monotonic() - panel.last_refresh >= 0.1:
            panel.refresh()
            panel.last_refresh = time.monotonic()
        root.after(5, pump)

    root.after(0, pump)
    try:
        root.mainloop()
    finally:
        if not panel.closed:
            for callback in root.tk.call('after', 'info'):
                root.after_cancel(callback)
            root.destroy()
