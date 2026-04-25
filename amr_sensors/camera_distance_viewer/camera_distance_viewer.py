#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32
from cv_bridge import CvBridge
import cv2

class CameraDistanceViewer(Node):
    def __init__(self):
        super().__init__('camera_distance_viewer')
        self.bridge = CvBridge()
        self.latest_distance = 0.0

        # Subscribe to depth image
        self.create_subscription(Image, '/os30a/depth/image_raw', self.image_callback, 10)

        # Subscribe to distance topic
        self.create_subscription(Float32, '/os30a/distance_center_m', self.distance_callback, 10)

    def distance_callback(self, msg):
        self.latest_distance = msg.data

    def image_callback(self, msg):
        # Convert ROS Image to OpenCV
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')

        # Normalize depth image for visualization
        display_image = cv2.convertScaleAbs(cv_image, alpha=255.0/5000)  # scale depth 0-5m to 0-255
        display_image = cv2.applyColorMap(display_image, cv2.COLORMAP_JET)

        # Overlay distance text
        cv2.putText(display_image, f"Distance: {self.latest_distance:.2f} m",
                    (50,50), cv2.FONT_HERSHEY_SIMPLEX, 1, (255,255,255), 2)

        # Show image
        cv2.imshow("OS30A Depth + Distance", display_image)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = CameraDistanceViewer()
    rclpy.spin(node)
    node.destroy_node()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
