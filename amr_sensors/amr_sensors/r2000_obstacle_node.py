#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
import requests
import socket
import struct
import numpy as np

class R2000ObstacleNode(Node):

    def __init__(self):
        super().__init__('r2000_obstacle_node')

        self.publisher = self.create_publisher(Bool, '/lidar_obstacle', 10)
        self.LIDAR_IP = "10.0.10.9"
        self.PC_IP = "10.0.10.5"
        self.PORT = 50000

        self.OBSTACLE_LIMIT = 0.1

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", self.PORT))

        base_url = f"http://{self.LIDAR_IP}/cmd"
        params = {"address": self.PC_IP, "port": self.PORT}

        res = requests.get(f"{base_url}/request_handle_udp", params=params)
        self.lidar_handle = res.json()["handle"]
        requests.get(
            f"{base_url}/set_scanoutput_config",
            params={"handle": self.lidar_handle, "packet_type": "A"}
        )

        requests.get(
            f"{base_url}/start_scanoutput",
            params={"handle": self.lidar_handle}
        )

        self.timer = self.create_timer(0.01, self.scan_loop)

        self.get_logger().info("R2000 LiDAR node started")

    def scan_loop(self):

        packet, _ = self.sock.recvfrom(65535)

        magic = struct.unpack_from("<H", packet, 0)[0]

        if magic != 0xA25C:
            return

        header_size = struct.unpack_from("<H", packet, 8)[0]
        packet_size = struct.unpack_from("<I", packet, 4)[0]

        payload_size = packet_size - header_size
        num_points = int(payload_size / 4)

        distances = []

        for i in range(num_points):

            offset = header_size + (i * 4)

            if offset + 4 > len(packet):
                break

            dist_mm = struct.unpack_from("<I", packet, offset)[0]

            if dist_mm > 0:
                distances.append(dist_mm / 1000.0)

        if len(distances) == 0:
            return

        distances = np.array(distances)

        total = len(distances)

        front_left = distances[0:int(total * 0.25)]
        front_right = distances[int(total * 0.75):total]

        front = np.concatenate((front_right, front_left))

        if len(front) == 0:
            return

        front_min = np.min(front)

        msg = Bool()

        if front_min < self.OBSTACLE_LIMIT:
            msg.data = True
            self.get_logger().warn(
                f"⚠ OBSTACLE DETECTED: {front_min:.2f} m"
            )

        else:

            msg.data = False

            self.get_logger().info(
                f"Clear path: {front_min:.2f} m"
            )

        self.publisher.publish(msg)
def main():
    import rclpy
    from rclpy.node import Node

    rclpy.init()
    node = R2000ObstacleNode()   # ← your class name
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

