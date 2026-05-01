#!/usr/bin/env python3
"""
camera_node.py
Line-following perception node.

Subscribes to /image_raw (sensor_msgs/Image).
Detects the track line using HSV colour thresholding (white/yellow line on dark surface).
Publishes a lateral error on /line_error (std_msgs/Float32):
  - 0.0  = line centred in frame
  - < 0  = line to the left  → steer left
  - > 0  = line to the right → steer right

The navigation_node (or a dedicated line-following controller) can blend
this signal with waypoint commands via the arbiter.
"""

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import Image
from std_msgs.msg import Float32
from cv_bridge import CvBridge


# --- Tunable parameters ---------------------------------------------------
# White line on red/orange athletics track.
# White = high brightness (V > 170), low saturation (S < 80), any hue.
LINE_HSV_LOW  = np.array([  0,   0, 170])   # low  (H, S, V)
LINE_HSV_HIGH = np.array([180,  80, 255])   # high (H, S, V)

# Use bottom 50 % of the frame (more ground, less horizon)
ROI_FRACTION  = 0.5

# Minimum contour area to be considered a valid line segment (pixels²)
MIN_CONTOUR_AREA = 500
# --------------------------------------------------------------------------


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.bridge = CvBridge()

        self.create_subscription(Image, '/image_raw', self.image_callback, qos)
        self.error_pub = self.create_publisher(Float32, '/line_error', 10)

        # Debug image: original frame with the detected line highlighted in green
        self.debug_pub = self.create_publisher(Image, '/camera/debug', 10)

        self.get_logger().info('Camera node started — waiting for frames.')

    def image_callback(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        h, w  = frame.shape[:2]

        # Keep only bottom ROI
        roi = frame[int(h * (1 - ROI_FRACTION)):h, :]

        # Convert to HSV and threshold for the line colour
        hsv  = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, LINE_HSV_LOW, LINE_HSV_HIGH)

        # Morphological cleanup
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        mask   = cv2.morphologyEx(mask, cv2.MORPH_OPEN,  kernel)
        mask   = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        # Build the debug image base (always published)
        debug = roi.copy()
        error = 0.0
        cx, cy = w / 2.0, float(roi.shape[0]) / 2.0

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        detected = False
        if contours:
            largest = max(contours, key=cv2.contourArea)
            if cv2.contourArea(largest) >= MIN_CONTOUR_AREA:
                M = cv2.moments(largest)
                if M['m00'] != 0:
                    cx = M['m10'] / M['m00']
                    cy = M['m01'] / M['m00']
                    error = (cx - w / 2.0) / (w / 2.0)
                    detected = True

        self.error_pub.publish(Float32(data=float(error)))

        # --- Debug image: always published ---
        # Tint detected pixels in red
        debug[mask > 0] = [0, 0, 200]
        # Centre reference line (blue)
        cv2.line(debug, (w // 2, 0), (w // 2, debug.shape[0]), (200, 0, 0), 1)
        if detected:
            # Centroid dot (green) only when line is found
            cv2.circle(debug, (int(cx), int(cy)), 8, (0, 255, 0), -1)
            label = f'err={error:+.2f}'
        else:
            label = 'NO LINE'
        cv2.putText(debug, label, (5, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        self.debug_pub.publish(
            self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
        )


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
