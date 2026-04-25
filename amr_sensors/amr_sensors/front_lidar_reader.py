#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan
import math

class LidarFull360Reader(Node):
    def __init__(self):
        super().__init__('lidar_full_360_reader')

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

    def lidar_callback(self, msg):
        self.get_logger().info("Processing FULL 360° LIDAR scan...")

        current_angle = msg.angle_min
        for distance in msg.ranges:
            if msg.range_min < distance < msg.range_max:
                # Convert to degrees
                angle_deg = math.degrees(current_angle)

                # Normalize angle to 0–360°
                if angle_deg < 0.0:
                    angle_deg += 360.0
                elif angle_deg >= 360.0:
                    angle_deg -= 360.0

                self.get_logger().info(
                    f"Angle: {angle_deg:.1f}°, Distance: {distance:.2f} m"
                )
            current_angle += msg.angle_increment

def main(args=None):
    rclpy.init(args=args)
    node = LidarFull360Reader()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
