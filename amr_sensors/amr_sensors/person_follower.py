#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
from cv_bridge import CvBridge
import cv2
import numpy as np
import struct

def create_tracker():
    """Create an OpenCV tracker instance (CSRT preferred, fallback to KCF)."""
    if hasattr(cv2, "TrackerCSRT_create"):
        return cv2.TrackerCSRT_create()
    if hasattr(cv2, "legacy") and hasattr(cv2.legacy, "TrackerCSRT_create"):
        return cv2.legacy.TrackerCSRT_create()
    if hasattr(cv2, "TrackerKCF_create"):
        return cv2.TrackerKCF_create()
    if hasattr(cv2, "legacy") and hasattr(cv2.legacy, "TrackerKCF_create"):
        return cv2.legacy.TrackerKCF_create()
    return None

class CameraLidarFusion(Node):
    def __init__(self):
        super().__init__('camera_lidar_fusion')

        # Subscriptions
        self.create_subscription(Image, '/camera/color/image_raw', self.image_callback, 10)
        self.create_subscription(PointCloud2, '/livox/lidar', self.lidar_callback, 10)

        self.bridge = CvBridge()
        self.latest_pointcloud = None

        # Detection + Tracking
        self.face_cascade = cv2.CascadeClassifier(cv2.data.haarcascades + 'haarcascade_frontalface_default.xml')
        self.tracker = None
        self.tracking = False
        self.detected_object_center = None
        self.latest_distance = None  # store distance for display

        self.get_logger().info("Camera + YDLidar fusion with Face Tracking & Distance ✅")

    def image_callback(self, msg):
        # Convert image to OpenCV
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        bbox = None

        # --- If tracking, update tracker ---
        if self.tracking and self.tracker is not None:
            ok, tbbox = self.tracker.update(frame)
            if ok:
                x, y, w, h = [int(v) for v in tbbox]
                bbox = (x, y, w, h)
            else:
                self.get_logger().info("⚠️ Tracker lost, switching to detection")
                self.tracking = False
                self.tracker = None

        # --- If not tracking, detect face ---
        if not self.tracking:
            faces = self.face_cascade.detectMultiScale(gray, scaleFactor=1.1, minNeighbors=5, minSize=(40, 40))
            if len(faces) > 0:
                # Pick largest face (closest)
                areas = [fw * fh for (_, _, fw, fh) in faces]
                best_i = int(np.argmax(areas))
                bbox = faces[best_i]

                # Initialize tracker
                tracker_inst = create_tracker()
                if tracker_inst is not None:
                    try:
                        tracker_inst.init(frame, tuple(bbox))
                        self.tracker = tracker_inst
                        self.tracking = True
                        self.get_logger().info("✅ Face detected & tracker initialized")
                    except Exception as e:
                        self.get_logger().warn(f"Tracker init failed: {e}")
                        self.tracker = None
                        self.tracking = False

        # --- Draw results ---
        if bbox is not None:
            x, y, w, h = bbox
            cx, cy = x + w // 2, y + h // 2
            self.detected_object_center = (cx, cy)

            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.circle(frame, (cx, cy), 5, (0, 0, 255), -1)

            # Show distance on frame
            if self.latest_distance is not None:
                text = f"{self.latest_distance:.2f} m"
                cv2.putText(frame, text, (x, y - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        else:
            self.detected_object_center = None
            self.latest_distance = None

        cv2.imshow("Camera", frame)
        cv2.waitKey(1)

    def lidar_callback(self, msg):
        self.latest_pointcloud = msg
        if self.detected_object_center is not None:
            distance = self.get_distance_from_lidar()
            if distance is not None:
                self.latest_distance = distance
                self.get_logger().info(f"📏 Distance to person: {distance:.2f} m")
            else:
                self.get_logger().info("⚠️ Face detected, but no lidar point found")

    def get_distance_from_lidar(self):
        """Get nearest lidar point in front of camera (very simple approximation)."""
        if self.latest_pointcloud is None:
            return None

        fmt = "<fff"  # XYZ
        step = self.latest_pointcloud.point_step
        data = self.latest_pointcloud.data

        distances = []
        for i in range(0, len(data), step):
            x, y, z = struct.unpack_from(fmt, data, i)
            if np.isnan(x) or np.isnan(y) or np.isnan(z):
                continue
            if z > 0:  # only points in front of camera
                distances.append(np.sqrt(x**2 + y**2 + z**2))

        if not distances:
            return None

        return float(min(distances))


def main(args=None):
    rclpy.init(args=args)
    node = CameraLidarFusion()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
