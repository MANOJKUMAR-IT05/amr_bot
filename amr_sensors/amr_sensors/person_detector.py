#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import os


class PersonDetector(Node):
   def __init__(self):
       super().__init__('person_detector')
       self.bridge = CvBridge()

       # Subscribe to raw camera feed
       self.sub = self.create_subscription(
           Image, '/image_raw', self.image_callback, 10)

       # Publish marked image
       self.pub = self.create_publisher(Image, '/image_marked', 10)

       # ✅ Use the system-installed haarcascade file
       cascade_file = "/usr/share/opencv4/haarcascades/haarcascade_frontalface_default.xml"

       if not os.path.exists(cascade_file):
           self.get_logger().error(f"Haarcascade file not found: {cascade_file}")
       else:
           self.get_logger().info(f"Loading Haarcascade from: {cascade_file}")

       self.person_cascade = cv2.CascadeClassifier(cascade_file)

   def image_callback(self, msg):
       frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")

       # Detect persons
       gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
       persons = self.person_cascade.detectMultiScale(
           gray,
           scaleFactor=1.1,
           minNeighbors=5,
           minSize=(60, 60)
       )

       # Draw bounding boxes
       for (x, y, w, h) in persons:
           cv2.rectangle(frame, (x, y), (x+w, y+h), (0, 255, 0), 2)

       # Publish processed image
       marked_msg = self.bridge.cv2_to_imgmsg(frame, "bgr8")
       self.pub.publish(marked_msg)

def main(args=None):
   rclpy.init(args=args)
   node = PersonDetector()
   rclpy.spin(node)
   node.destroy_node()
   rclpy.shutdown()


if __name__ == '__main__':
   main()