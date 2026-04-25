#!/usr/bin/env python3
import sys
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from PyQt5.QtWidgets import QApplication, QWidget
from PyQt5.QtGui import QPixmap, QPainter, QTransform
from PyQt5.QtCore import QTimer
# ---------------- Robot Visualizer ----------------
class RobotVisualizer(Node, QWidget):
    def __init__(self, path_points):
        Node.__init__(self, "robot_visualizer")
        QWidget.__init__(self)

        # Load robot image
        self.robot_pixmap = QPixmap(
            "/home/npd/Desktop/amr_bot/src/modbus_interface/modbus_interface/car.png"
        )

        # Path points (from saved automation path)
        self.path_points = path_points

        # Robot pose (canvas coordinates)
        self.x = 100
        self.y = 100
        self.yaw = 0.0

        # Subscribe to odometry feedback
        self.create_subscription(Odometry, "/amr_controller/odom_noisy", self.odom_callback, 10)

        # UI setup
        self.setWindowTitle("AMR Path Visualization")
        self.setGeometry(100, 100, 600, 600)

        # Timer for canvas refresh
        self.timer = QTimer()
        self.timer.timeout.connect(self.update)
        self.timer.start(100)  # refresh every 100ms
    def odom_callback(self, msg):
        # Convert odometry pose into canvas coordinates
        self.x = 300 + msg.pose.pose.position.x * 50
        self.y = 300 - msg.pose.pose.position.y * 50

        # Convert quaternion -> yaw
        q = msg.pose.pose.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny_cosp, cosy_cosp)
    def paintEvent(self, event):
        painter = QPainter(self)
        # Draw the automation path lines
        for i in range(len(self.path_points) - 1):
            p1 = self.path_points[i]
            p2 = self.path_points[i + 1]
            painter.drawLine(p1[0], p1[1], p2[0], p2[1])

        # Draw robot image rotated at its current pose
        transform = QTransform()
        transform.translate(self.x, self.y)
        transform.rotate(-math.degrees(self.yaw))
        rotated = self.robot_pixmap.transformed(transform)
        painter.drawPixmap(self.x, self.y, rotated)

# ---------------- Main Entry ----------------
def main(path_points):
    rclpy.init()
    app = QApplication(sys.argv)
    visualizer = RobotVisualizer(path_points)
    visualizer.show()

    # Spin ROS inside Qt loop
    def spin_once():
        rclpy.spin_once(visualizer, timeout_sec=0.01)
    timer = QTimer()
    timer.timeout.connect(spin_once)
    timer.start(10)

    sys.exit(app.exec_())
    rclpy.shutdown()
