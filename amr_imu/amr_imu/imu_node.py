#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32
import serial
import time
import re

STRAIGHT_DEADBAND_DEG = 3.0  # ± degrees considered straight

class IMUNode(Node):
    def __init__(self):
        super().__init__('imu_node')

        # Publishers
        self.state_pub = self.create_publisher(String, '/amr/turn_state', 10)
        self.angle_pub = self.create_publisher(Float32, '/amr/turn_angle', 10)

        # Parameters
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 9600)

        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value

        try:
            self.ser = serial.Serial(port, baud, timeout=1)
            time.sleep(2)
            self.get_logger().info(f"IMU connected on {port} @ {baud}")
        except Exception as e:
            self.get_logger().error(f"IMU connection failed: {e}")
            return

        self.yaw_ref = None   # straight reference
        self.timer = self.create_timer(0.02, self.read_imu)

        self.get_logger().info("IMU node started (straight-path deviation mode)")

    def normalize_angle(self, angle):
        while angle > 180:
            angle -= 360
        while angle < -180:
            angle += 360
        return angle

    def read_imu(self):
        if self.ser.in_waiting == 0:
            return

        try:
            line = self.ser.readline().decode(errors='ignore').strip()
            if not line:
                return

            # Expected:
            # GYRO_Z:-12.35,YAW:45.80
            match = re.search(
                r'GYRO_Z\s*:\s*(-?\d+\.?\d*)\s*,\s*YAW\s*:\s*(-?\d+\.?\d*)',
                line.upper()
            )

            if not match:
                return

            yaw = float(match.group(2))

            # Set straight reference ONCE
            if self.yaw_ref is None:
                self.yaw_ref = yaw
                self.get_logger().info(f"Straight reference set at {yaw:.2f}°")
                return

            # Deviation from straight path
            deviation = self.normalize_angle(yaw - self.yaw_ref)

            # Determine state
            if abs(deviation) <= STRAIGHT_DEADBAND_DEG:
                state = "STRAIGHT"
                deviation = 0.0
            elif deviation > 0:
                state = "TURNING_LEFT"
            else:
                state = "TURNING_RIGHT"

            # Publish deviation angle
            angle_msg = Float32()
            angle_msg.data = deviation
            self.angle_pub.publish(angle_msg)

            # Publish state
            state_msg = String()
            state_msg.data = state
            self.state_pub.publish(state_msg)

            self.get_logger().info(
                f"deviation={deviation:.2f}° | state={state}"
            )

        except Exception as e:
            self.get_logger().warn(f"IMU error: {e}")

def main():
    rclpy.init()
    node = IMUNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
