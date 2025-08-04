import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2
import numpy as np

class HeadPoseEstimator(Node):
    def __init__(self):
        super().__init__('head_pose_estimator')
        self.bridge = CvBridge()

        self.image_sub = self.create_subscription(
            Image, '/camera/color/image_raw', self.image_callback, 10)

        self.caminfo_sub = self.create_subscription(
            CameraInfo, '/camera/color/camera_info', self.caminfo_callback, 10)

        self.intrinsics = None

    def caminfo_callback(self, msg):
        self.intrinsics = {
            'fx': msg.k[0],
            'fy': msg.k[4],
            'cx': msg.k[2],
            'cy': msg.k[5]
        }

    def image_callback(self, msg):
        if not self.intrinsics:
            return

        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # Example: You must replace this with actual landmark detection
        image_points = np.array([
            (320, 240),     # Nose tip
            (320, 200),     # Chin
            (280, 220),     # Left eye
            (360, 220),     # Right eye
            (300, 260),     # Left mouth corner
            (340, 260)      # Right mouth corner
        ], dtype="double")

        model_points = np.array([
            (0.0, 0.0, 0.0),             # Nose tip
            (0.0, -330.0, -65.0),        # Chin
            (-225.0, 170.0, -135.0),     # Left eye
            (225.0, 170.0, -135.0),      # Right eye
            (-150.0, -150.0, -125.0),    # Left mouth
            (150.0, -150.0, -125.0)      # Right mouth
        ])

        camera_matrix = np.array([
            [self.intrinsics['fx'], 0, self.intrinsics['cx']],
            [0, self.intrinsics['fy'], self.intrinsics['cy']],
            [0, 0, 1]
        ], dtype="double")

        dist_coeffs = np.zeros((4, 1))  # Assuming no lens distortion

        success, rotation_vector, translation_vector = cv2.solvePnP(
            model_points, image_points, camera_matrix, dist_coeffs)

        if success:
            self.get_logger().info(f"Rotation: {rotation_vector.ravel()}, Translation: {translation_vector.ravel()}")

def main(args=None):
    rclpy.init(args=args)
    node = HeadPoseEstimator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

