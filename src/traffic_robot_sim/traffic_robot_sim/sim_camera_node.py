#!/usr/bin/env python3
"""
Synthetic Camera Node
Generates camera images with 4 traffic signs based on robot position.
Signs: Stop → Slow Down → Speed Up → Stop
"""

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
import numpy as np
import cv2
import math


# 4 signs along the road (all on left side, y≈3)
# (name, x_pos, y_pos, color_bgr, label_text)
SIGNS = [
    ('Stop',      -12.0,  3.0, (0, 0, 200),   'STOP'),
    ('SlowDown',   -2.0,  3.0, (0, 180, 255),  'SLOW'),
    ('SpeedUp',     8.0,  3.0, (0, 200, 0),    'FAST'),
    ('Stop2',      18.0,  3.0, (0, 0, 200),   'STOP'),
]

VIEW_RANGE = 10.0
VIEW_LATERAL = 8.0


class SimCameraNode(Node):
    def __init__(self):
        super().__init__('sim_camera')
        self.img_w = 640
        self.img_h = 480

        self.image_pub = self.create_publisher(Image, '/camera/image_raw', 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_cb, 10)

        self.robot_x = -20.5
        self.robot_y = 0.0
        self.robot_yaw = 0.0

        self.timer = self.create_timer(0.1, self.publish_frame)
        self.frame_count = 0
        self.get_logger().info('Synthetic camera ready. Publishing 640x480 @ 10Hz.')

    def odom_cb(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny, cosy)

    def publish_frame(self):
        frame = np.zeros((self.img_h, self.img_w, 3), dtype=np.uint8)

        # Sky
        frame[:self.img_h // 2, :] = (60, 50, 45)
        # Road
        frame[self.img_h // 2:, :] = (50, 50, 50)

        # Road markings
        road_y = self.img_h // 2 + 30
        for i in range(0, self.img_w, 80):
            cv2.rectangle(frame, (i, road_y - 1), (i + 30, road_y + 1),
                          (0, 150, 150), -1)

        # Draw signs
        visible = []
        for name, sx, sy, color, label in SIGNS:
            dx = sx - self.robot_x
            dy = sy - self.robot_y
            cos_yaw = math.cos(self.robot_yaw)
            sin_yaw = math.sin(self.robot_yaw)
            forward = dx * cos_yaw + dy * sin_yaw
            lateral = -dx * sin_yaw + dy * cos_yaw

            if 0.3 < forward < VIEW_RANGE and abs(lateral) < VIEW_LATERAL:
                visible.append((name, forward, lateral, color, label))

        visible.sort(key=lambda s: -s[1])

        for name, fwd, lat, color, label in visible:
            scale = max(0.25, 1.0 - (fwd / VIEW_RANGE) * 0.8)
            sign_size = int(150 * scale)

            cx = self.img_w // 2 - int(lat * 40 * scale)
            horizon = self.img_h // 2
            cy = horizon - int(60 * scale)

            x1 = max(0, cx - sign_size // 2)
            y1 = max(0, cy - sign_size // 2)
            x2 = min(self.img_w, cx + sign_size // 2)
            y2 = min(self.img_h, cy + sign_size // 2)

            if x2 - x1 > 20 and y2 - y1 > 20:
                # Pole
                pole_x = (x1 + x2) // 2
                pole_bottom = min(self.img_h, y2 + int(80 * scale))
                cv2.line(frame, (pole_x, y2), (pole_x, pole_bottom),
                         (40, 30, 60), max(2, int(4 * scale)))

                # Sign board
                cv2.rectangle(frame, (x1, y1), (x2, y2), color, -1)

                # Label text on sign
                font_scale = max(0.3, scale * 0.8)
                text_size = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX,
                                            font_scale, 2)[0]
                tx = cx - text_size[0] // 2
                ty = cy + text_size[1] // 2
                cv2.putText(frame, label, (tx, ty),
                            cv2.FONT_HERSHEY_SIMPLEX, font_scale,
                            (255, 255, 255), 2)

        # Position overlay
        self.frame_count += 1
        cv2.putText(frame, f'x={self.robot_x:.1f}',
                    (10, self.img_h - 10), cv2.FONT_HERSHEY_SIMPLEX,
                    0.35, (100, 100, 100), 1)

        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_link'
        msg.height = self.img_h
        msg.width = self.img_w
        msg.encoding = 'bgr8'
        msg.is_bigendian = False
        msg.step = self.img_w * 3
        msg.data = frame.tobytes()
        self.image_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimCameraNode()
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
