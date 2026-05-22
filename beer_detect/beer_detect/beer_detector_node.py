# beer_detector/beer_detector_node.py
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
from ultralytics import YOLO
import numpy as np
import cv2

BOTTLE_CLASS_ID = 39  # COCO class for 'bottle'

class BeerDetectorNode(Node):
    def __init__(self):
        super().__init__('beer_detector_node')
        self.bridge = CvBridge()
        self.model = YOLO('yolov8n.pt')

        self.fx = self.fy = self.cx = self.cy = None  # intrinsics

        # Subscribers
        self.create_subscription(CameraInfo,
            '/camera/color/camera_info',
            self.camera_info_cb, 10)
        self.create_subscription(Image,
            '/camera/color/image_raw',
            self.rgb_cb, 10)
        self.create_subscription(Image,
            '/camera/aligned_depth_to_color/image_raw',
            self.depth_cb, 10)

        # Publisher
        self.pos_pub = self.create_publisher(
            PointStamped, '/beer_bottle/position', 10)

        self.latest_depth = None
        self.get_logger().info('Beer detector node started')

    def camera_info_cb(self, msg):
        # Extract intrinsics once
        self.fx = msg.k[0]
        self.fy = msg.k[4]
        self.cx = msg.k[2]
        self.cy = msg.k[5]

    def depth_cb(self, msg):
        self.latest_depth = self.bridge.imgmsg_to_cv2(
            msg, desired_encoding='passthrough')

    def rgb_cb(self, msg):
        if self.latest_depth is None or self.fx is None:
            return

        rgb = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        results = self.model(rgb, verbose=False)[0]

        for box in results.boxes:
            if int(box.cls[0]) != BOTTLE_CLASS_ID:
                continue
            if float(box.conf[0]) < 0.5:
                continue

            # Bounding box center pixel
            x1, y1, x2, y2 = map(int, box.xyxy[0])
            u = (x1 + x2) // 2
            v = (y1 + y2) // 2

            # Sample depth (in mm, convert to meters)
            z_mm = self.latest_depth[v, u]
            if z_mm == 0:
                continue  # invalid depth pixel
            z = z_mm / 1000.0

            # Back-project to 3D using pinhole model
            x = (u - self.cx) * z / self.fx
            y = (v - self.cy) * z / self.fy

            # Publish
            point_msg = PointStamped()
            point_msg.header = msg.header
            point_msg.point.x = x
            point_msg.point.y = y
            point_msg.point.z = z

            self.pos_pub.publish(point_msg)
            self.get_logger().info(
                f'Beer bottle at X={x:.3f} Y={y:.3f} Z={z:.3f} m')

def main(args=None):
    rclpy.init(args=args)
    node = BeerDetectorNode()
    rclpy.spin(node)
    rclpy.shutdown()
