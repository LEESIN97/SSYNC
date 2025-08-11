#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Float32MultiArray, Float32
from trajectory_msgs.msg import JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory, GripperCommand
from control_msgs.msg import GripperCommand as GripperCommandMsg

# ==== 장착/인식 보정 ====
SWAP_PITCH_YAW = True
INVERT_PITCH   = True
INVERT_YAW     = False
INVERT_ROLL    = False

# ==== joint2 오프셋(도) ====
J2_OFFSET_DEG = 20.0
J2_OFFSET_RAD = math.radians(J2_OFFSET_DEG)

# ==== Gripper 미세 조향(스캔 제거) ====
GRIPPER_MAX_RAD          = 0.010
GRIPPER_K_YAW            = 0.030
GRIPPER_ACTIVE_YAW_DEG   = 10.0
GRIPPER_LPF_ALPHA        = 0.40
GRIPPER_SLEW_RAD_PER_SEC = 0.040
GRIPPER_SEND_PERIOD_S    = 0.25

# 얼굴 입력 타임아웃(그리퍼 미세조향 중지)
FACE_TIMEOUT_S = 0.6

# ==== Depth error -> joint 보정 게인 (라디안/미터) ====
# depth_err = target - current  ( +면 더 멀어져야 함 )
KZ_TO_J2 = +0.8
KZ_TO_J3 = +0.3

# ==== Joint limits ====
J1_MIN, J1_MAX = -1.5,  1.5
J2_MIN, J2_MAX = -1.0,  1.0
J3_MIN, J3_MAX = -1.2,  1.2
J4_MIN, J4_MAX = -1.8,  1.8


class HeadposeToJointNode(Node):
    def __init__(self):
        super().__init__('headpose_to_joint_node')

        # Arm action client
        self.action_client = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.get_logger().info('Waiting for /arm_controller/follow_joint_trajectory...')
        self.action_client.wait_for_server()

        # Gripper action client
        self.gripper_action_client = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd')
        self.get_logger().info('Waiting for /gripper_controller/gripper_cmd...')
        self.gripper_action_client.wait_for_server()

        # RPY & DepthErr subscribers
        self.create_subscription(Float32MultiArray, '/headpose/rpy', self.headpose_callback, qos_profile_sensor_data)
        self.create_subscription(Float32, '/face/depth_err', self.depth_err_cb, 10)

        # 상태
        self.last_rpy_time = time.monotonic()

        self.depth_err = 0.0
        self.last_depth_t = 0.0

        self.gripper_target = 0.0
        self.gripper_pos = 0.0
        self.last_gripper_send = 0.0

        self.get_logger().info('Headpose→Joint (camera-down + vertical-inversion + depth_err to j2/j3 + gripper micro-steer) started.')

    # ---- Depth error callback ----
    def depth_err_cb(self, msg: Float32):
        self.depth_err = float(msg.data)
        self.last_depth_t = time.monotonic()

    # ---- RPY callback ----
    def headpose_callback(self, msg: Float32MultiArray):
        now = time.monotonic()
        self.last_rpy_time = now

        if len(msg.data) < 3:
            self.get_logger().warn('Received RPY data has fewer than 3 elements.')
            return

        # deg -> rad
        r = math.radians(msg.data[0])
        p = math.radians(msg.data[1])
        y = math.radians(msg.data[2])

        # camera-down: swap p<->y
        if SWAP_PITCH_YAW:
            p, y = y, p

        # inversion
        if INVERT_PITCH: p = -p
        if INVERT_YAW:   y = -y
        if INVERT_ROLL:  r = -r

        # 기본 매핑 (+ joint2 오프셋)
        j1 = self.clamp(y * 0.5,  J1_MIN, J1_MAX)
        j2 = self.clamp(-p * 0.5 + J2_OFFSET_RAD, J2_MIN, J2_MAX)
        j3 = self.clamp(p * 0.3,  J3_MIN, J3_MAX)
        j4 = self.clamp(r * 0.5,  J4_MIN, J4_MAX)

        # 최신 depth_err가 있으면 j2/j3에 미세 보정
        if now - self.last_depth_t <= 0.30:
            j2 = self.clamp(j2 + KZ_TO_J2 * self.depth_err, J2_MIN, J2_MAX)
            j3 = self.clamp(j3 + KZ_TO_J3 * self.depth_err, J3_MIN, J3_MAX)

        # 전송
        pt = JointTrajectoryPoint()
        pt.positions = [j1, j2, j3, j4]
        pt.time_from_start.sec = 1

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']
        goal.trajectory.points = [pt]
        self.action_client.send_goal_async(goal)

        # 그리퍼 미세 yaw 보정
        self.update_gripper_micro(now, y)

    # ---- Gripper micro-steer ----
    def update_gripper_micro(self, now, yaw_rad):
        # 얼굴 입력이 끊기면 조향 중지
        if now - self.last_rpy_time > FACE_TIMEOUT_S:
            return

        if abs(math.degrees(yaw_rad)) <= GRIPPER_ACTIVE_YAW_DEG:
            desired = self.clamp(GRIPPER_K_YAW * yaw_rad, -GRIPPER_MAX_RAD, GRIPPER_MAX_RAD)
        else:
            desired = 0.0

        # LPF
        self.gripper_target = (GRIPPER_LPF_ALPHA * desired +
                               (1.0 - GRIPPER_LPF_ALPHA) * self.gripper_target)

        # Slew + 주기 제한
        dt = max(1e-3, now - self.last_gripper_send)
        max_step = GRIPPER_SLEW_RAD_PER_SEC * dt
        new_pos = self.clamp(self.gripper_target,
                             self.gripper_pos - max_step,
                             self.gripper_pos + max_step)

        if (now - self.last_gripper_send) < GRIPPER_SEND_PERIOD_S:
            return
        if abs(new_pos - self.gripper_pos) < 1e-4:
            return

        self.gripper_pos = new_pos
        self.last_gripper_send = now

        goal = GripperCommand.Goal()
        goal.command = GripperCommandMsg()
        goal.command.position = float(self.gripper_pos)
        goal.command.max_effort = 0.0
        self.gripper_action_client.send_goal_async(goal)

    # ---- utils ----
    @staticmethod
    def clamp(v, lo, hi):
        return max(lo, min(hi, v))


def main(args=None):
    rclpy.init(args=args)
    node = HeadposeToJointNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

