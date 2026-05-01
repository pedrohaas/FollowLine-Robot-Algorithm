#!/usr/bin/env python3
"""
arbiter_node.py
Command multiplexer with safety watchdog.

Priority (highest first):
  1. E-Stop  → zero velocity, unconditional
  2. Teleop  → manual RC, if /cmd_vel_joy received within 500 ms
  3. Auto    → navigation, if /cmd_vel_auto received within 200 ms
  4. Timeout → zero velocity (no source active)

Inputs:  /cmd_vel_auto  (navigation_node)
         /cmd_vel_joy   (RC teleop driver)
         /e_stop_button (std_msgs/Bool)
Output:  /cmd_vel       (dsPIC motor driver)
"""

import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


TELEOP_TIMEOUT_S = 0.5   # seconds before teleop source is considered stale
AUTO_TIMEOUT_S   = 0.5   # raised from 0.2 → tolerates 10fps camera latency


class ArbiterNode(Node):
    def __init__(self):
        super().__init__('arbiter_node')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=3,
        )
        qos_estop = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(Twist, '/cmd_vel_auto', self.auto_callback,  qos)
        self.create_subscription(Twist, '/cmd_vel_joy',  self.joy_callback,   qos)
        self.create_subscription(Bool,  '/e_stop_button', self.estop_callback, qos_estop)

        self.motor_pub = self.create_publisher(Twist, '/cmd_vel', qos)

        self.estop   = False
        self.auto_cmd  = Twist()
        self.joy_cmd   = Twist()
        self.t_auto  = 0.0
        self.t_joy   = 0.0

        # Watchdog runs at 50 Hz
        self.create_timer(0.02, self.watchdog)
        self.get_logger().info('Arbiter node started.')

    def estop_callback(self, msg: Bool):
        self.estop = msg.data
        if self.estop:
            self.get_logger().fatal('E-STOP ACTIVE — motors zeroed.')
            self.motor_pub.publish(Twist())

    def joy_callback(self, msg: Twist):
        self.joy_cmd = msg
        self.t_joy   = time.monotonic()

    def auto_callback(self, msg: Twist):
        self.auto_cmd = msg
        self.t_auto   = time.monotonic()

    def watchdog(self):
        if self.estop:
            self.motor_pub.publish(Twist())
            return

        now = time.monotonic()
        joy_fresh  = (now - self.t_joy)  < TELEOP_TIMEOUT_S
        auto_fresh = (now - self.t_auto) < AUTO_TIMEOUT_S

        if joy_fresh:
            self.motor_pub.publish(self.joy_cmd)
        elif auto_fresh:
            self.motor_pub.publish(self.auto_cmd)
        else:
            # Both sources stale → safe stop
            self.motor_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = ArbiterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
