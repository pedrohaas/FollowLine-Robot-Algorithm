#!/usr/bin/env python3
"""
dashboard_node.py
Single-terminal status dashboard. Subscribes to all key topics and
prints a refreshing compact panel — no extra terminal needed.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, Bool
import time
import sys
import os


# ANSI helpers
CLEAR  = '\033[2J\033[H'
BOLD   = '\033[1m'
RESET  = '\033[0m'
GREEN  = '\033[92m'
RED    = '\033[91m'
YELLOW = '\033[93m'
CYAN   = '\033[96m'
GRAY   = '\033[90m'


def bar(value, min_val=-1.0, max_val=1.0, width=20):
    """ASCII bar for a normalised value."""
    norm = (value - min_val) / (max_val - min_val)
    filled = int(norm * width)
    filled = max(0, min(width, filled))
    center = width // 2
    b = ['-'] * width
    b[center] = '|'
    for i in range(min(filled, center), center):
        b[i] = '█'
    for i in range(center, min(filled, width)):
        b[i] = '█'
    color = GREEN if abs(value) < 0.3 else (YELLOW if abs(value) < 0.7 else RED)
    return color + '[' + ''.join(b) + ']' + RESET


class DashboardNode(Node):
    def __init__(self):
        super().__init__('dashboard_node')

        self.create_subscription(Float32, '/line_error',    self._cb_error,  10)
        self.create_subscription(Twist,   '/cmd_vel',       self._cb_cmdvel, 10)
        self.create_subscription(Twist,   '/cmd_vel_auto',  self._cb_auto,   10)
        self.create_subscription(Bool,    '/e_stop_button', self._cb_estop,  10)

        self.line_error  = 0.0
        self.cmd_linear  = 0.0
        self.cmd_angular = 0.0
        self.auto_linear = 0.0
        self.auto_angular= 0.0
        self.estop       = False

        self.t_error  = 0.0
        self.t_cmd    = 0.0
        self.t_auto   = 0.0

        # Refresh at 4 Hz
        self.create_timer(0.25, self._draw)

    def _cb_error(self, m):
        self.line_error = m.data
        self.t_error = time.monotonic()

    def _cb_cmdvel(self, m):
        self.cmd_linear  = m.linear.x
        self.cmd_angular = m.angular.z
        self.t_cmd = time.monotonic()

    def _cb_auto(self, m):
        self.auto_linear  = m.linear.x
        self.auto_angular = m.angular.z
        self.t_auto = time.monotonic()

    def _cb_estop(self, m):
        self.estop = m.data

    def _age(self, t):
        """Returns colored age string."""
        if t == 0.0:
            return GRAY + 'no data' + RESET
        age = time.monotonic() - t
        if age < 0.5:
            return GREEN + f'{age:.2f}s ago' + RESET
        if age < 1.5:
            return YELLOW + f'{age:.2f}s ago' + RESET
        return RED + f'{age:.1f}s ago — STALE' + RESET

    def _draw(self):
        now_str = time.strftime('%H:%M:%S')

        estop_str = (RED + BOLD + ' 🚨 E-STOP ACTIVE ' + RESET
                     if self.estop else GREEN + ' ✅ E-STOP clear ' + RESET)

        # Determine active mode from which source is fresh
        t_now = time.monotonic()
        if self.estop:
            mode = RED + 'STOPPED (E-STOP)' + RESET
        elif (t_now - self.t_cmd) < 0.5 and self.cmd_linear != 0.0:
            mode = GREEN + 'AUTONOMOUS' + RESET
        elif (t_now - self.t_auto) > 0.2 and (t_now - self.t_cmd) > 0.5:
            mode = YELLOW + 'IDLE / TIMEOUT' + RESET
        else:
            mode = CYAN + 'STARTING...' + RESET

        # Line error direction hint
        if abs(self.line_error) < 0.05:
            direction = '  ↑ straight'
        elif self.line_error > 0:
            direction = '→ line right'
        else:
            direction = '← line left '

        out = (
            CLEAR +
            BOLD + CYAN +
            '╔══════════════════════════════════════╗\n'
            '║     🚗  VOITURE RC — DASHBOARD       ║\n'
            '╚══════════════════════════════════════╝\n' +
            RESET +
            f'  {now_str}   Mode: {mode}\n'
            f'  E-Stop: {estop_str}\n\n' +
            BOLD + '  ── CAMERA / LINE DETECTION ── ' + RESET + f' {self._age(self.t_error)}\n' +
            f'  Error : {self.line_error:+.3f}  {direction}\n'
            f'  Level : {bar(self.line_error)}\n\n' +
            BOLD + '  ── LINE FOLLOW OUTPUT ──      ' + RESET + f' {self._age(self.t_auto)}\n' +
            f'  Linear  : {self.auto_linear:+.3f} m/s\n'
            f'  Angular : {self.auto_angular:+.3f} rad/s\n\n' +
            BOLD + '  ── MOTOR COMMAND (/cmd_vel) ──' + RESET + f' {self._age(self.t_cmd)}\n' +
            f'  Linear  : {self.cmd_linear:+.3f} m/s\n'
            f'  Angular : {self.cmd_angular:+.3f} rad/s\n'
            f'  Forward : {bar(self.cmd_linear, -1, 1)}\n'
            f'  Steering: {bar(self.cmd_angular, -1, 1)}\n\n' +
            GRAY + '  Press Ctrl+C to stop all nodes.\n' + RESET
        )
        sys.stdout.write(out)
        sys.stdout.flush()


def main(args=None):
    rclpy.init(args=args)
    node = DashboardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
