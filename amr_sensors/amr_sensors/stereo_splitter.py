#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2

class StereoRGBProcessor(Node):
    def __init__(self):
        super().__init__('stereo_rgb_processor')

        # Subscriber to raw camera feed
        self.sub = self.create_subscription(Image, '/image_raw', self.callback, 10)

        # Publishers
        self.pub_left_rgb = self.create_publisher(Image, '/left/rgb/image_raw', 10)
        self.pub_right_rgb = self.create_publisher(Image, '/right/rgb/image_raw', 10)
        self.pub_stereo_rgb = self.create_publisher(Image, '/stereo/rgb/image_raw', 10)

        self.bridge = CvBridge()

    def callback(self, msg):
        # Convert ROS Image message to OpenCV (BGR8)
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')


        # Split image into left and right
        height, width, _ = cv_image.shape
        mid = width // 2
        left_img = cv_image[:, :mid]
        right_img = cv_image[:, mid:]

        # ✅ Ensure both are RGB
        left_rgb = cv2.cvtColor(left_img, cv2.COLOR_BGR2RGB)
        right_rgb = cv2.cvtColor(right_img, cv2.COLOR_BGR2RGB)

        # Create stereo RGB combined (side by side)
        stereo_rgb = cv2.hconcat([left_rgb, right_rgb])

        # Convert back to ROS messages
        left_msg = self.bridge.cv2_to_imgmsg(left_rgb, encoding='rgb8')
        right_msg = self.bridge.cv2_to_imgmsg(right_rgb, encoding='rgb8')
        stereo_msg = self.bridge.cv2_to_imgmsg(stereo_rgb, encoding='rgb8')

        # Preserve timestamp and frame_id
        left_msg.header = msg.header
        right_msg.header = msg.header
        stereo_msg.header = msg.header

        # Publish
        self.pub_left_rgb.publish(left_msg)
        self.pub_right_rgb.publish(right_msg)
        self.pub_stereo_rgb.publish(stereo_msg)

def main(args=None):
    rclpy.init(args=args)
    node = StereoRGBProcessor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
