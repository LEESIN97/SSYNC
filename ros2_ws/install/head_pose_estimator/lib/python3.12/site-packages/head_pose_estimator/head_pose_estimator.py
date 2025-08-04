import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import mediapipe as mp
import tf_transformations
import tf2_ros
from geometry_msgs.msg import TransformStamped


class HeadPoseEstimator(Node):
    def __init__(self):
        super().__init__('head_pose_estimator')
        self.bridge = CvBridge()

        # Subscribe to RGB and depth
        self.create_subscription(Image, '/camera/camera/color/image_raw', self.rgb_callback, 10)
        self.create_subscription(Image, '/camera/camera/depth/image_rect_raw', self.depth_callback, 10)

        # TF broadcaster
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # Camera intrinsics
        self.fx = 650.251117
        self.fy = 645.628904
        self.cx = 317.393894
        self.cy = 243.529564
        self.camera_matrix = np.array([[self.fx, 0, self.cx],
                                       [0, self.fy, self.cy],
                                       [0, 0, 1]], dtype=np.float64)
        self.dist_coeffs = np.array([0.143498, -0.330296, 0.002746, -0.007886, 0.0], dtype=np.float64)

        # MediaPipe face mesh
        self.mp_face_mesh = mp.solutions.face_mesh
        self.face_mesh = self.mp_face_mesh.FaceMesh(static_image_mode=False)

        # Frame buffers
        self.rgb_image = None
        self.depth_image = None

    def depth_callback(self, msg):
        self.depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')

    def rgb_callback(self, msg):
        self.rgb_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        if self.depth_image is None:
            return

        # Face landmark detection
        results = self.face_mesh.process(cv2.cvtColor(self.rgb_image, cv2.COLOR_BGR2RGB))
        if not results.multi_face_landmarks:
            return

        landmarks = results.multi_face_landmarks[0]
        h, w, _ = self.rgb_image.shape

        # Select key facial points
        indices = [1, 33, 263, 61, 291, 199]
        image_points = []
        object_points = []

        for idx in indices:
            lm = landmarks.landmark[idx]
            u, v = int(lm.x * w), int(lm.y * h)
            if u < 0 or v < 0 or u >= w or v >= h:
                return
            z = self.depth_image[v, u] / 1000.0
            if z == 0:
                return
            x = (u - self.cx) * z / self.fx
            y = (v - self.cy) * z / self.fy

            image_points.append([u, v])
            object_points.append([x, y, z])

        image_points = np.array(image_points, dtype=np.float64)
        object_points = np.array(object_points, dtype=np.float64)

        success, rvec, tvec = cv2.solvePnP(
            object_points, image_points,
            self.camera_matrix, self.dist_coeffs,
            flags=cv2.SOLVEPNP_ITERATIVE
        )
        if not success:
            self.get_logger().warn("solvePnP failed.")
            return

        # Convert to quaternion
        rot_mat, _ = cv2.Rodrigues(rvec)
        T = np.eye(4)
        T[:3, :3] = rot_mat
        quat = tf_transformations.quaternion_from_matrix(T)

        # Broadcast TF from camera_link → head_pose
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "camera_link"
        t.child_frame_id = "head_pose"
        t.transform.translation.x = float(tvec[0])
        t.transform.translation.y = float(tvec[1])
        t.transform.translation.z = float(tvec[2])
        t.transform.rotation.x = quat[0]
        t.transform.rotation.y = quat[1]
        t.transform.rotation.z = quat[2]
        t.transform.rotation.w = quat[3]

        self.tf_broadcaster.sendTransform(t)
        self.get_logger().info("Published TF: camera_link -> head_pose")


def main(args=None):
    rclpy.init(args=args)
    node = HeadPoseEstimator()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

