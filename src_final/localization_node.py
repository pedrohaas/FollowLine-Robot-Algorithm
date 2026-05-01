#!/usr/bin/env python3
"""
localization_node.py
Fuses GNSS (/fix) and IMU (/rpy) into /odom (nav_msgs/Odometry).
Converts WGS84 lat/lon to local XY using a fixed origin (first GPS fix).
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

from gpsd_client.msg import GpsFix
from icm20948_driver.msg import RPY


def wgs84_to_local(lat, lon, lat0, lon0):
    """Converts lat/lon to local XY meters relative to origin (lat0, lon0)."""
    R = 6371000.0
    x = R * math.radians(lon - lon0) * math.cos(math.radians(lat0))
    y = R * math.radians(lat - lat0)
    return x, y


class LocalizationNode(Node):
    def __init__(self):
        super().__init__('localization_node')

        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.create_subscription(GpsFix, '/fix', self.gps_callback, qos_reliable)
        self.create_subscription(RPY, '/rpy', self.imu_callback, qos_reliable)

        self.odom_pub = self.create_publisher(Odometry, '/odom', qos_reliable)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Local origin: set on first valid GPS fix
        self.origin_lat = None
        self.origin_lon = None

        # Current state
        self.x = 0.0
        self.y = 0.0
        self.yaw_deg = 0.0   # degrees, from IMU
        self.gps_valid = False

        self.get_logger().info('Localization node started.')

    def gps_callback(self, msg: GpsFix):
        if msg.status.status < 0:
            # No fix yet
            return

        if self.origin_lat is None:
            # Lock the local coordinate origin on first valid fix
            self.origin_lat = msg.latitude
            self.origin_lon = msg.longitude
            self.get_logger().info(
                f'GPS origin locked: ({self.origin_lat:.6f}, {self.origin_lon:.6f})'
            )

        self.x, self.y = wgs84_to_local(
            msg.latitude, msg.longitude,
            self.origin_lat, self.origin_lon
        )
        self.gps_valid = True
        self.publish_odom()

    def imu_callback(self, msg: RPY):
        self.yaw_deg = msg.yaw
        if self.gps_valid:
            self.publish_odom()

    def publish_odom(self):
        now = self.get_clock().now().to_msg()
        yaw_rad = math.radians(self.yaw_deg)

        # Odometry message
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0

        # Quaternion from yaw only (2D robot)
        odom.pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
        odom.pose.pose.orientation.w = math.cos(yaw_rad / 2.0)

        self.odom_pub.publish(odom)

        # TF: odom → base_link
        tf = TransformStamped()
        tf.header.stamp = now
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_link'
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.translation.z = 0.0
        tf.transform.rotation.z = math.sin(yaw_rad / 2.0)
        tf.transform.rotation.w = math.cos(yaw_rad / 2.0)
        self.tf_broadcaster.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
