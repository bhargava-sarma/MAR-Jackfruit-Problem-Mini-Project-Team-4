#!/usr/bin/env python3
"""
Synthetic Physics Node
Replaces Gazebo's physics engine entirely.
- Subscribes to /cmd_vel
- Publishes /odom based on differential drive kinematics
- No GPU, no rendering, no Gazebo needed

This solves the ogre2/EGL crashes on hybrid NVIDIA GPUs.
"""

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist, Quaternion, TransformStamped
from nav_msgs.msg import Odometry
import math
import time


class SimPhysicsNode(Node):
    def __init__(self):
        super().__init__('sim_physics')

        # Robot state
        self.x = -20.5   # Start at west end of road
        self.y = 0.0
        self.yaw = 0.0

        # Velocity commands
        self.lin_vel = 0.0
        self.ang_vel = 0.0

        # Robot parameters (matching SDF)
        self.wheel_separation = 0.36
        self.wheel_radius = 0.10

        # Publishers
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        # Subscribers
        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_cb, 10)

        # Physics update at 50 Hz
        self.dt = 0.02
        self.timer = self.create_timer(self.dt, self.physics_step)
        self.last_time = time.time()

        self.get_logger().info(
            f'Synthetic physics ready. Robot at ({self.x:.1f}, {self.y:.1f}). '
            f'Publishing /odom at 50Hz.')

    def cmd_cb(self, msg):
        self.lin_vel = msg.linear.x
        self.ang_vel = msg.angular.z

    def physics_step(self):
        now = time.time()
        dt = now - self.last_time
        self.last_time = now

        # Clamp dt to avoid large jumps
        dt = min(dt, 0.1)

        # Differential drive kinematics
        if abs(self.ang_vel) < 1e-6:
            # Straight line
            self.x += self.lin_vel * math.cos(self.yaw) * dt
            self.y += self.lin_vel * math.sin(self.yaw) * dt
        else:
            # Arc
            r = self.lin_vel / self.ang_vel
            self.x += r * (math.sin(self.yaw + self.ang_vel * dt) - math.sin(self.yaw))
            self.y += r * (math.cos(self.yaw) - math.cos(self.yaw + self.ang_vel * dt))
            self.yaw += self.ang_vel * dt

        # Normalize yaw
        self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))

        # Publish odometry
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0

        # Quaternion from yaw
        odom.pose.pose.orientation = self._yaw_to_quat(self.yaw)

        odom.twist.twist.linear.x = self.lin_vel
        odom.twist.twist.angular.z = self.ang_vel

        self.odom_pub.publish(odom)

    @staticmethod
    def _yaw_to_quat(yaw):
        q = Quaternion()
        q.x = 0.0
        q.y = 0.0
        q.z = math.sin(yaw / 2.0)
        q.w = math.cos(yaw / 2.0)
        return q


def main(args=None):
    rclpy.init(args=args)
    node = SimPhysicsNode()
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
