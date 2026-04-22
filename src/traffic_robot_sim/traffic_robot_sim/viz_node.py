#!/usr/bin/env python3
"""
Visualization Node for Traffic Sign Detection
- Publishes odom→base_link TF transform from /odom topic
- Subscribes to /traffic_sign/detection (String)
- Publishes MarkerArray on /detection_markers for RViz2
"""

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import time


class VizNode(Node):
    def __init__(self):
        super().__init__('traffic_sign_viz')
        self.declare_parameter('marker_lifetime', 4.0)
        self.marker_lifetime = self.get_parameter('marker_lifetime').value

        # TF broadcaster for odom → base_link
        self.tf_broadcaster = TransformBroadcaster(self)

        # Publisher for RViz2 markers
        self.marker_pub = self.create_publisher(
            MarkerArray, '/detection_markers', 10)

        # Subscribe to detection results
        self.detection_sub = self.create_subscription(
            String, '/traffic_sign/detection', self.detection_cb, 10)

        # Subscribe to odometry for robot position + TF
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_cb, 10)

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_z = 0.0
        self.robot_orientation = None  # Will hold quaternion from odom
        self.marker_id = 0
        self.active_markers = []

        # Timer to publish markers (wall clock to work before sim clock)
        self.timer = self.create_timer(0.5, self.publish_markers)

        # Timer to continuously publish TF (wall clock, high rate)
        # This ensures odom frame always exists in RViz2
        self.tf_timer = self.create_timer(0.05, self.publish_tf)

        self.get_logger().info('Visualization node ready. Publishing TF + detection markers.')

    def odom_cb(self, msg):
        """Track robot position from odometry."""
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        self.robot_z = msg.pose.pose.position.z
        self.robot_orientation = msg.pose.pose.orientation

    def publish_tf(self):
        """Continuously broadcast odom→base_footprint TF at 20Hz."""
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = self.robot_x
        t.transform.translation.y = self.robot_y
        t.transform.translation.z = self.robot_z
        if self.robot_orientation:
            t.transform.rotation = self.robot_orientation
        else:
            t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)

    def detection_cb(self, msg):
        """Create a floating text marker for each detection."""
        marker = Marker()
        marker.header.frame_id = 'odom'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'traffic_signs'
        marker.id = self.marker_id
        self.marker_id += 1
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD

        # Place marker above the robot's current position
        marker.pose.position.x = self.robot_x
        marker.pose.position.y = self.robot_y
        marker.pose.position.z = self.robot_z + 1.5
        marker.pose.orientation.w = 1.0

        marker.scale.z = 0.6  # text height

        # Color based on sign type
        text = msg.data
        if 'Stop' in text:
            marker.color.r, marker.color.g, marker.color.b = 1.0, 0.0, 0.0
        elif 'Speed' in text:
            marker.color.r, marker.color.g, marker.color.b = 1.0, 0.5, 0.0
        elif 'Yield' in text:
            marker.color.r, marker.color.g, marker.color.b = 1.0, 1.0, 0.0
        elif 'No entry' in text:
            marker.color.r, marker.color.g, marker.color.b = 1.0, 0.0, 0.0
        elif 'caution' in text.lower() or 'General' in text:
            marker.color.r, marker.color.g, marker.color.b = 1.0, 0.8, 0.0
        elif 'Priority' in text or 'Turn' in text or 'Keep' in text:
            marker.color.r, marker.color.g, marker.color.b = 0.2, 0.5, 1.0
        else:
            marker.color.r, marker.color.g, marker.color.b = 0.0, 1.0, 0.3
        marker.color.a = 1.0

        marker.text = text
        marker.lifetime.sec = int(self.marker_lifetime)
        marker.lifetime.nanosec = int(
            (self.marker_lifetime - int(self.marker_lifetime)) * 1e9)

        self.active_markers.append((time.time(), marker))
        self.get_logger().info(f'[VIZ] Marker: {text}')

    def publish_markers(self):
        """Publish active markers and prune expired ones."""
        now = time.time()
        self.active_markers = [
            (t, m) for t, m in self.active_markers
            if now - t < self.marker_lifetime
        ]

        if not self.active_markers:
            return

        ma = MarkerArray()
        ma.markers = [m for _, m in self.active_markers]
        self.marker_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = VizNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    try:
        rclpy.shutdown()
    except Exception:
        pass


if __name__ == '__main__':
    main()
