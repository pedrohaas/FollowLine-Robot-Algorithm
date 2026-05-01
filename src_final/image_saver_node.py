#!/usr/bin/env python3
"""
image_saver_node.py
Saves one snapshot every SAVE_INTERVAL seconds from:
  - /image_raw     → raw camera frame (saved as JPEG)
  - /camera/debug  → processed frame with line detection overlay

Images are saved to /home/pi/images/<session_timestamp>/
with filenames: raw_<timestamp>.jpg and debug_<timestamp>.jpg
"""

import os
import time
from datetime import datetime

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


SAVE_INTERVAL = 0.5  # seconds — 2 fps, suitable for GIF/video generation
SAVE_DIR_BASE = '/home/pi/images'


class ImageSaverNode(Node):
    def __init__(self):
        super().__init__('image_saver_node')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.bridge = CvBridge()
        self.last_raw   = None
        self.last_debug = None

        self.create_subscription(Image, '/image_raw',     self._cb_raw,   qos)
        self.create_subscription(Image, '/camera/debug',  self._cb_debug, qos)

        # Create session folder named with start time
        session = datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
        self.save_dir = os.path.join(SAVE_DIR_BASE, session)
        os.makedirs(self.save_dir, exist_ok=True)

        self.create_timer(SAVE_INTERVAL, self._save_snapshot)
        self.get_logger().info(
            f'Image saver started — saving every {SAVE_INTERVAL}s to {self.save_dir}'
        )

    def _cb_raw(self, msg: Image):
        try:
            self.last_raw = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'raw conversion error: {e}')

    def _cb_debug(self, msg: Image):
        try:
            self.last_debug = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'debug conversion error: {e}')

    def _save_snapshot(self):
        ts = datetime.now().strftime('%H-%M-%S')

        if self.last_raw is not None:
            path = os.path.join(self.save_dir, f'raw_{ts}.jpg')
            cv2.imwrite(path, self.last_raw, [cv2.IMWRITE_JPEG_QUALITY, 90])
            self.get_logger().info(f'Saved raw → {path}')
        else:
            self.get_logger().warn('No raw image received yet — skipping snapshot.')

        if self.last_debug is not None:
            path = os.path.join(self.save_dir, f'debug_{ts}.jpg')
            cv2.imwrite(path, self.last_debug, [cv2.IMWRITE_JPEG_QUALITY, 90])
            self.get_logger().info(f'Saved debug → {path}')
        else:
            self.get_logger().warn('No debug image received yet — skipping snapshot.')


def main(args=None):
    rclpy.init(args=args)
    node = ImageSaverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
