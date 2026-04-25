#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import math


class FrontLidarReader(Node):
    def __init__(self):
        super().__init__('front_lidar_reader')

        # ✅ Manually set the detection angle in degrees (between 0 and 360)
        self.detection_angle_deg = 90   # <---- CHANGE HERE (e.g. 90, 180, 240, 360)
        self.detection_angle_rad = math.radians(self.detection_angle_deg)

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.lidar_callback,
            qos_profile
        )

        self.cmd_vel_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.stop_sent = False

    def lidar_callback(self, msg):
        obstacle_detected = False
        points = []

        # ✅ Center the detection sector at the front (0°), spread half to each side
        half_angle = self.detection_angle_rad / 2
        front_min_rad = -half_angle
        front_max_rad = half_angle

        current_angle = msg.angle_min

        for r in msg.ranges:
            if not (msg.range_min < r < msg.range_max):
                current_angle += msg.angle_increment
                continue

            if front_min_rad <= current_angle <= front_max_rad:
                x = r * math.cos(current_angle)
                y = r * math.sin(current_angle)
                points.append((x, y))

                # Obstacle check: closer than 0.5 meters
                if r <= 0.5:
                    self.get_logger().warn(
                        f"Obstacle at {r:.2f} m, angle {math.degrees(current_angle):.2f}°, X: {x:.2f}, Y: {y:.2f}"
                    )
                    obstacle_detected = True
                    break

            current_angle += msg.angle_increment

        if points:
            self.get_logger().info("Detected points in sector (meters):")
            for (x, y) in points:
                self.get_logger().info(f"X: {x:.2f}, Y: {y:.2f}")

        # Stop robot if obstacle detected
        if obstacle_detected and not self.stop_sent:
            self.stop_robot()
            self.stop_sent = True
        elif not obstacle_detected and self.stop_sent:
            self.stop_sent = False

    def stop_robot(self):
        stop_msg = Twist()
        stop_msg.linear.x = 0.0
        stop_msg.angular.z = 0.0
        self.cmd_vel_pub.publish(stop_msg)
        self.get_logger().info("STOP command sent to /cmd_vel")


def main(args=None):
    rclpy.init(args=args)
    node = FrontLidarReader()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
