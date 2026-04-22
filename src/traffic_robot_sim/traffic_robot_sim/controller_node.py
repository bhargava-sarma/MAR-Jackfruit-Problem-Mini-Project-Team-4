#!/usr/bin/env python3
"""
Robot Controller Node
Drives the robot along the road and reacts to traffic sign detections:
  - Stop (1st): Stop for 5 seconds, then resume
  - Slow down:  Reduce speed to 0.2 m/s
  - Speed up:   Increase speed to 0.6 m/s
  - Stop (2nd): Stop permanently
"""

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from std_msgs.msg import String
import time


class RobotController(Node):
    def __init__(self):
        super().__init__('robot_controller')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.det_sub = self.create_subscription(
            String, '/traffic_sign/detection', self.detection_cb, 10)

        self.timer = self.create_timer(0.05, self.tick)   # 20 Hz

        self.speed = 0.45         # Default forward speed
        self.stopped = False      # Permanently stopped
        self.pause_until = 0.0    # Wall-clock time to resume after pause
        self.stop_count = 0       # Number of Stop signs encountered

        self.get_logger().info(
            'Robot controller started. Driving at 0.45 m/s.')

    def detection_cb(self, msg):
        text = msg.data.lower()

        if 'stop' in text:
            self.stop_count += 1
            if self.stop_count == 1:
                # First stop: pause for 5 seconds
                self.pause_until = time.time() + 5.0
                self.get_logger().info(
                    '>>> STOP SIGN #1: Stopping for 5 seconds...')
            else:
                # Second stop: permanent
                self.stopped = True
                self.get_logger().info(
                    '>>> STOP SIGN #2: Robot stopped permanently.')

        elif 'slow' in text:
            self.speed = 0.2
            self.get_logger().info(
                '>>> SLOW DOWN: Reducing speed to 0.2 m/s')

        elif 'speed' in text:
            self.speed = 0.6
            self.get_logger().info(
                '>>> SPEED UP: Increasing speed to 0.6 m/s')

    def tick(self):
        msg = Twist()

        if self.stopped:
            self.pub.publish(msg)
            return

        if time.time() < self.pause_until:
            # Paused at stop sign
            self.pub.publish(msg)
            return

        msg.linear.x = self.speed
        msg.angular.z = 0.0
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = RobotController()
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
