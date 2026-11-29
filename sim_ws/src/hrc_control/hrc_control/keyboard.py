"""Focused-window key release or terminal timeout dead-man control."""
import math
import select
import sys
import termios
import time
import tty

from geometry_msgs.msg import TwistStamped
from rclpy.node import Node

from .common import COMMAND_QOS, Timing, freeze_parameters, parameter, positive, spin_main


class KeyboardNode(Node):
    """Publish W/S forward/reverse and Space stop at 20 Hz."""

    def __init__(self):
        super().__init__('keyboard_node')
        self.terminal = parameter(self, 'terminal', False)
        self.timeout = positive(self, 'input_timeout', 0.25)
        self.value, self.last_key, self.saved_terminal = 0.0, -math.inf, None
        self.keys, self.window = set(), None
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', COMMAND_QOS)
        self.timing = Timing(self, 20.0)
        if self.terminal:
            if not sys.stdin.isatty():
                raise RuntimeError('Terminal mode requires an interactive TTY')
            self.saved_terminal = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
            self.get_logger().info('W forward, S reverse, Space stop, Q quit; timeout dead-man (no key-release events)')
        else:
            import tkinter as tk
            self.window = tk.Tk()
            self.window.title('HRC keyboard dead-man')
            tk.Label(self.window, text='Hold W: forward phase\nHold S: reverse phase\nRelease / Space / focus loss: stop\nQ: close\nArming is a separate ROS service.', padx=35, pady=25).pack()
            self.window.bind('<KeyPress>', self.press)
            self.window.bind('<KeyRelease>', self.release)
            self.window.bind('<FocusOut>', lambda event: self.keys.clear())
            self.window.protocol('WM_DELETE_WINDOW', self.close_window)
        self.create_timer(0.05, self.tick, clock=self.timing.clock)
        freeze_parameters(self)

    def press(self, event):
        key = event.keysym.lower()
        if key == 'q':
            self.close_window()
        elif key == 'space':
            self.keys.clear()
        elif key in ('w', 's'):
            self.keys.add(key)

    def release(self, event):
        self.keys.discard(event.keysym.lower())

    def close_window(self):
        self.keys.clear()
        self.publish(0.0)
        raise KeyboardInterrupt

    def publish(self, value):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = value
        self.pub.publish(msg)

    def tick(self):
        self.timing.tick()
        if self.terminal:
            while select.select([sys.stdin], [], [], 0)[0]:
                key = sys.stdin.read(1).lower()
                if key in ('q', '\x03'):
                    raise KeyboardInterrupt
                self.value = {'w': 1.0, 's': -1.0}.get(key, 0.0)
                self.last_key = time.monotonic()
            if time.monotonic() - self.last_key > self.timeout:
                self.value = 0.0
        else:
            self.window.update()
            self.value = float('w' in self.keys) - float('s' in self.keys)
        self.publish(self.value)

    def destroy_node(self):
        if self.context.ok():
            self.publish(0.0)
        if self.saved_terminal:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.saved_terminal)
        if self.window:
            self.window.destroy()
        return super().destroy_node()


def main():
    spin_main(KeyboardNode)
