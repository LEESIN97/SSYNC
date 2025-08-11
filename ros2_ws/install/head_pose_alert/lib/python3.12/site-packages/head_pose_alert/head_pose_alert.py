
#!/usr/bin/env python3
# -*- coding:utf-8 -*-

import sys
import time
import cv2
import numpy as np
import pyrealsense2 as rs

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Int16MultiArray, Float32MultiArray, Float32
from collections import deque
import ament_index_python

from . import service

# ===== 주기/스로틀 설정 =====
PROCESS_HZ = 8.0        # 추론 호출 주기(Hz) — 더 줄이고 싶으면 5.0/2.0 등으로
PUBLISH_MAX_HZ = 2.0    # 퍼블리시 최대 주기(Hz): 이보다 자주 내보내지 않음

# ===== 변화량 트리거(크게 변하면 즉시 발행) =====
MIN_DEG_DELTA = 2.0       # R/P/Y 중 하나라도 이 각도(도) 이상 변하면 즉시 퍼블리시
MIN_DEPTH_DELTA_M = 0.02  # depth_err가 2cm 이상 변하면 즉시 퍼블리시


class HeadPoseAlert(Node):
    def __init__(self):
        super().__init__('head_pose_node')

        # ===== Params =====
        param = self.declare_parameter('threshold', [-35.0, 35.0, 10.0, -10.0])
        self.threshold = param.get_parameter_value().double_array_value
        if len(self.threshold) != 4:
            self.get_logger().warn("Invalid threshold param. Using default.")
            self.threshold = [-35.0, 35.0, 10.0, -10.0]

        # 5cm 더 멀어지기 타깃 관련
        self.depth_target_m = None
        self.target_offset_m = 0.05  # 5 cm
        self.depth_tol_m = 0.01      # 1 cm (현재는 표시용/옵션)

        # ===== Publishers =====
        self.rpyPub      = self.create_publisher(Float32MultiArray, '/headpose/rpy', qos_profile_sensor_data)
        self.alertPub    = self.create_publisher(Int16MultiArray,   '/headpose/alert', qos_profile_sensor_data)
        self.depthPub    = self.create_publisher(Float32,           '/face/depth', 10)       # m
        self.depthErrPub = self.create_publisher(Float32,           '/face/depth_err', 10)   # m (target - current)

        self.rpyMsg = Float32MultiArray()
        self.alertMsg = Int16MultiArray()
        self.alert_check = deque(maxlen=90)

        # ===== Load models =====
        pkg_dir = ament_index_python.get_resource('packages', 'head_pose_alert')[1]
        weights_dir = '/'.join(pkg_dir.split('/')[:4]) + '/src/head_pose_alert/head_pose_alert/weights/'

        self.fd = service.UltraLightFaceDetecion(weights_dir + "RFB-320.tflite", conf_threshold=0.95)
        self.fa = service.DepthFacialLandmarks(weights_dir + "sparse_face.tflite")
        self.handler = getattr(service, "pose")

        # ===== RealSense init =====
        ctx = rs.context()
        if len(ctx.query_devices()) == 0:
            self.get_logger().error("No RealSense device connected.")
            raise RuntimeError("No RealSense device connected")

        self.pipeline = rs.pipeline()
        config = rs.config()
        config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        self.align = rs.align(rs.stream.color)
        self.pipeline.start(config)

        # ===== 퍼블리시 스로틀 상태 =====
        self._last_pub_t = 0.0
        self._last_pub_rpy = [None, None, None]  # [roll_deg, pitch_deg, yaw_deg]
        self._last_pub_depth_err = None

        # ===== Timer =====
        self.create_timer(1.0 / PROCESS_HZ, self.publishAlert)
        self.get_logger().info("✅ HeadPoseAlert node initialized (RPY+depth_err with throttled publishing)")

    def publishAlert(self):
        try:
            frames = self.pipeline.wait_for_frames()
            frames = self.align.process(frames)
            color_frame = frames.get_color_frame()
            depth_frame = frames.get_depth_frame()
            if not color_frame or not depth_frame:
                # self.get_logger().warn("No frames received from RealSense.")
                return

            frame = np.asanyarray(color_frame.get_data())
            boxes, scores = self.fd.inference(frame)
            if boxes is None or len(boxes) == 0:
                return

            # 가장 큰 얼굴 1개
            x, y, w, h = sorted(boxes, key=lambda b: b[2] * b[3], reverse=True)[0]
            cx = int(x + w / 2)
            cy = int(y + h / 2)

            # ===== 얼굴 중심 5x5 뎁스 중앙값(m) =====
            win = 2
            vals = []
            for dy in range(-win, win + 1):
                for dx in range(-win, win + 1):
                    px = min(max(0, cx + dx), depth_frame.get_width() - 1)
                    py = min(max(0, cy + dy), depth_frame.get_height() - 1)
                    d = depth_frame.get_distance(px, py)
                    if d > 0:
                        vals.append(d)
            if not vals:
                return
            depth_m = float(np.median(vals))

            # 타깃: 현재 + 5cm (최초 1회)
            if self.depth_target_m is None:
                self.depth_target_m = depth_m + self.target_offset_m
                self.get_logger().info(f"[Depth] target set to current+0.05m = {self.depth_target_m:.3f} m")

            depth_err_m = self.depth_target_m - depth_m  # +면 더 멀어져야 함

            # ===== RPY/Alert 계산 =====
            feed = frame.copy()
            pyr = None
            for results in self.fa.get_landmarks(feed, np.array([[x, y, w, h]])):
                pyr = self.handler(frame, results, (224, 255, 255))
                if pyr is not None and len(pyr) >= 3:
                    break
            if pyr is None or len(pyr) < 3:
                return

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

            # RPY 퍼블리시 순서 유지: [roll, pitch, yaw] = [pyr[2], pyr[0], pyr[1]]
            r_deg, p_deg, y_deg = pyr[2], pyr[0], pyr[1]

            # ===== 퍼블리시 조건: 스로틀 + 변화량 트리거 =====
            now = time.monotonic()
            time_ok = (now - self._last_pub_t) >= (1.0 / PUBLISH_MAX_HZ)

            prev = self._last_pub_rpy
            rpy_ok = (
                prev[0] is None or
                abs(r_deg - prev[0]) >= MIN_DEG_DELTA or
                abs(p_deg - prev[1]) >= MIN_DEG_DELTA or
                abs(y_deg - prev[2]) >= MIN_DEG_DELTA
            )

            de_prev = self._last_pub_depth_err
            depth_ok = (de_prev is None) or (abs(depth_err_m - de_prev) >= MIN_DEPTH_DELTA_M)

            if time_ok or rpy_ok or depth_ok:
                # --- 퍼블리시 ---
                self.depthPub.publish(Float32(data=depth_m))
                self.depthErrPub.publish(Float32(data=depth_err_m))

                self.rpyMsg.data = [r_deg, p_deg, y_deg]
                self.alertMsg.data = [alert_num, alert_warn]
                self.rpyPub.publish(self.rpyMsg)
                self.alertPub.publish(self.alertMsg)

                # 상태 업데이트
                self._last_pub_t = now
                self._last_pub_rpy = [r_deg, p_deg, y_deg]
                self._last_pub_depth_err = depth_err_m

            # ===== 디버그 뷰(옵션) =====
            cv2.circle(frame, (cx, cy), 4, (0, 255, 0), -1)
            cv2.putText(frame, f"Depth {depth_m:.2f}m  Err {depth_err_m:+.2f}m",
                        (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA)
            cv2.imshow("Head Pose Frame", frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                self.get_logger().info("Q pressed. Shutting down.")
                rclpy.shutdown()

        except Exception as e:
            self.get_logger().error(f"❌ Exception in publishAlert: {e}")


def main():
    rclpy.init()
    try:
        node = HeadPoseAlert()
    except Exception as e:
        print(f"[head_pose_alert] init failed: {e}", file=sys.stderr)
        rclpy.shutdown()
        return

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

