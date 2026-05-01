#!/usr/bin/env python3
"""
linefollow_node.py
Indoor test mode — no GPS needed.

Reads the lateral error from /line_error (camera_node output) and
converts it into a Twist command on /cmd_vel_auto, which the arbiter
forwards to the motors.

  error = 0.0  → line centred → go straight
  error > 0.0  → line to the right → steer right
  error < 0.0  → line to the left  → steer left
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from geometry_msgs.msg import Twist

import time


class LineFollowNode(Node):
    def __init__(self):
        super().__init__('linefollow_node')

        # --- Dynamic ROS 2 Parameters ---
        self.declare_parameter('base_speed', 0.15)
        self.declare_parameter('min_speed', 0.1)
        self.declare_parameter('kp', 0.4)
        self.declare_parameter('kd', 0.1)
        self.declare_parameter('max_steer', 0.5)
        self.declare_parameter('deadband', 0.05)
        self.declare_parameter('line_timeout', 1.0)

        self.create_subscription(Float32, '/line_error', self.error_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_auto', 10)

        self.last_error     = 0.0
        self.last_signal_t  = time.monotonic()
        
        # States for PD control
        self.prev_error = 0.0
        self.last_control_time = time.monotonic()

        # Control loop at 10 Hz — matches the camera framerate
        self.create_timer(0.1, self.control_loop)
        self.get_logger().info('Line-follow node started (PD tracking active).')

    def error_callback(self, msg: Float32):
        self.last_error    = msg.data
        self.last_signal_t = time.monotonic()

    def control_loop(self):
        now = time.monotonic()
        line_timeout = self.get_parameter('line_timeout').value

        # Safety: stop if camera stopped sending (line lost)
        if now - self.last_signal_t > line_timeout:
            self.get_logger().warn('Line signal lost — stopping.', throttle_duration_sec=2.0)
            self.cmd_pub.publish(Twist())
            # reset PD memory to avoid huge spikes when it reconnects
            self.prev_error = 0.0
            self.last_control_time = now
            return

        error = self.last_error

        # Fetch tuning params
        base_speed = self.get_parameter('base_speed').value
        min_speed  = self.get_parameter('min_speed').value
        kp         = self.get_parameter('kp').value
        kd         = self.get_parameter('kd').value
        max_steer  = self.get_parameter('max_steer').value
        deadband   = self.get_parameter('deadband').value

        # Calculate time delta for derivative
        dt = now - self.last_control_time
        if dt <= 0.0:
            dt = 0.1

        de_dt = (error - self.prev_error) / dt
        self.last_control_time = now
        self.prev_error = error

        # Deadband: ignore tiny errors
        if abs(error) < deadband:
            error = 0.0
            de_dt = 0.0

        # PD steering calculation
        # Note: negative because positive error (line right) -> steer right (negative z)
        raw_steer_cmd = - (kp * error + kd * de_dt)
        steer_cmd = max(-max_steer, min(max_steer, raw_steer_cmd))

        # Dynamic linear speed mapping. Steer magnitude limits speed.
        # If absolute steering is big, penalty is high -> closer to min_speed.
        speed_penalty = (abs(steer_cmd) / max_steer) * (base_speed - min_speed)
        current_speed = max(min_speed, base_speed - speed_penalty)

        cmd = Twist()
        cmd.linear.x  = float(current_speed)
        cmd.angular.z = float(steer_cmd)

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = LineFollowNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
