#!/usr/bin/env python3
# -*- coding:utf-8 -*-

import cv2
import numpy as np
import pyrealsense2 as rs
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray, Float32MultiArray
from rclpy.qos import qos_profile_sensor_data
from collections import deque
import ament_index_python

from . import service


class HeadPoseAlert(Node):
    def __init__(self):
        super().__init__('head_pose_node')

        # Declare threshold parameter (safe default)
        param = self.declare_parameter('threshold', [-35.0, 35.0, 10.0, -10.0])
        self.threshold = param.get_parameter_value().double_array_value
        if len(self.threshold) != 4:
            self.get_logger().warn("Invalid threshold param. Using default.")
            self.threshold = [-35.0, 35.0, 10.0, -10.0]

        # Publishers
        self.rpyPub = self.create_publisher(Float32MultiArray, '/headpose/rpy', qos_profile_sensor_data)
        self.alertPub = self.create_publisher(Int16MultiArray, '/headpose/alert', qos_profile_sensor_data)

        self.rpyMsg = Float32MultiArray()
        self.alertMsg = Int16MultiArray()
        self.alert_check = deque(maxlen=90)

        # Load model files
        pkg_dir = ament_index_python.get_resource('packages', 'head_pose_alert')[1]
        weights_dir = '/'.join(pkg_dir.split('/')[:4]) + '/src/head_pose_alert/head_pose_alert/weights/'

        self.fd = service.UltraLightFaceDetecion(weights_dir + "RFB-320.tflite", conf_threshold=0.95)
        self.fa = service.DepthFacialLandmarks(weights_dir + "sparse_face.tflite")
        self.handler = getattr(service, "pose")

        # RealSense camera init
        self.pipeline = rs.pipeline()
        config = rs.config()
        config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        self.pipeline.start(config)

        self.create_timer(1.0 / 30.0, self.publishAlert)
        self.get_logger().info("✅ HeadPoseAlert node initialized with RealSense D435")

    def publishAlert(self):
        try:
            frames = self.pipeline.wait_for_frames()
            color_frame = frames.get_color_frame()
            if not color_frame:
                self.get_logger().warn("No color frame received from RealSense.")
                return

            frame = np.asanyarray(color_frame.get_data())
            boxes, scores = self.fd.inference(frame)

            # ✅ NumPy truth value 오류 방지
            if boxes is None or len(boxes) == 0:
                return

            feed = frame.copy()

            for results in self.fa.get_landmarks(feed, boxes):
                pyr = self.handler(frame, results, (224, 255, 255))
                if pyr is None or len(pyr) < 3:
                    continue

                l_thr, r_thr, u_thr, d_thr = self.threshold

                # Left-Right
                lr = 1 if pyr[1] <= l_thr else 2 if pyr[1] >= r_thr else 0
                # Up-Down
                ud = 1 if pyr[0] >= u_thr else 2 if pyr[0] <= d_thr else 0

                alert_num = lr + ud * 3
                alert_warn = 0
                self.alert_check.append(alert_num)
                if len(self.alert_check) == 90 and self.alert_check.count(0) <= 10:
                    alert_warn = 1

                self.rpyMsg.data = [pyr[2], pyr[0], pyr[1]]
                self.alertMsg.data = [alert_num, alert_warn]

                self.rpyPub.publish(self.rpyMsg)
                self.alertPub.publish(self.alertMsg)

                cv2.imshow("Head Pose Frame", frame)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    self.get_logger().info("Q pressed. Shutting down.")
                    rclpy.shutdown()

        except Exception as e:
            self.get_logger().error(f"❌ Exception in publishAlert: {e}")


def main():
    rclpy.init()
    node = HeadPoseAlert()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("KeyboardInterrupt. Exiting.")
    finally:
        try:
            node.pipeline.stop()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        cv2.destroyAllWindows()

