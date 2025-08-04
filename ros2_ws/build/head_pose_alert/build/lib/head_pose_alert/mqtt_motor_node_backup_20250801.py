#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState

import paho.mqtt.client as mqtt
import threading
import math

# 조인트 ID ↔ 이름 매핑
JOINT_MAP = {
    '11': 'joint1',
    '12': 'joint2',
    '13': 'joint3',
    '14': 'joint4',
}

# 조인트 이름 → 인덱스
JOINT_INDEX = {
    'joint1': 0,
    'joint2': 1,
    'joint3': 2,
    'joint4': 3,
}

# 조인트 제한 (라디안)
JOINT_LIMITS = {
    'joint1': (-3.14, 3.14),
    'joint2': (-2.61, 2.61),
    'joint3': (-2.36, 2.36),
    'joint4': (-3.14, 3.14),
}

class MqttMotorNode(Node):
    def __init__(self):
        super().__init__('mqtt_motor_node')

        # 현재 조인트 위치 초기화
        self.joint_positions = [0.0] * 4
        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']

        # joint_states 구독
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)

        # 액션 클라이언트
        self.action_client = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.action_client.wait_for_server()

        # MQTT 클라이언트
        self.mqtt_client = mqtt.Client()
        self.mqtt_client.on_connect = self.on_mqtt_connect
        self.mqtt_client.on_message = self.on_mqtt_message
        self.mqtt_client.connect("localhost", 1883, 60)

        # MQTT 루프 실행 (권장: loop_start)
        self.mqtt_client.loop_start()

        self.get_logger().info("🚀 MQTT Motor Node Started")

    def joint_state_callback(self, msg):
        name_to_index = {name: i for i, name in enumerate(msg.name)}
        try:
            self.joint_positions = [
                msg.position[name_to_index['joint1']],
                msg.position[name_to_index['joint2']],
                msg.position[name_to_index['joint3']],
                msg.position[name_to_index['joint4']],
            ]
        except KeyError:
            self.get_logger().warn("⚠️ joint_states에 필요한 조인트 정보가 없습니다.")

    def clamp(self, value, min_val, max_val):
        return max(min(value, max_val), min_val)

    def on_mqtt_connect(self, client, userdata, flags, rc):
        if rc == 0:
            self.get_logger().info("✅ MQTT 연결 성공")
        else:
            self.get_logger().error(f"❌ MQTT 연결 실패 (rc={rc})")
            return

        # 모든 조인트 + 방향 조합 구독
        for joint_id in JOINT_MAP.keys():
            for direction in ['cw', 'ccw']:
                topic = f"/motor/{joint_id}/{direction}"
                client.subscribe(topic)
                self.get_logger().info(f"📡 구독: {topic}")

    def on_mqtt_message(self, client, userdata, msg):
        try:
            self.get_logger().info(f"[MQTT 수신] topic={msg.topic}, payload={msg.payload}")

            topic_parts = msg.topic.strip('/').split('/')
            if len(topic_parts) != 3:
                self.get_logger().warn("❌ 잘못된 토픽 형식")
                return

            joint_id, direction = topic_parts[1], topic_parts[2].lower()
            if joint_id not in JOINT_MAP or direction not in ['cw', 'ccw']:
                self.get_logger().warn("❌ 잘못된 joint_id 또는 direction")
                return

            joint_name = JOINT_MAP[joint_id]
            idx = JOINT_INDEX[joint_name]
            limit_min, limit_max = JOINT_LIMITS[joint_name]

            delta = math.radians(10)
            if direction == 'ccw':
                delta *= -1

            # joint_state 수신 전이라면 무시
            if self.joint_positions is None or len(self.joint_positions) < 4:
                self.get_logger().warn("❗ joint_states 미수신 상태. 명령 무시.")
                return

            new_positions = self.joint_positions[:]
            new_positions[idx] = self.clamp(
                self.joint_positions[idx] + delta,
                limit_min, limit_max
            )

            # 액션 전송
            traj_point = JointTrajectoryPoint()
            traj_point.positions = new_positions
            traj_point.time_from_start.sec = 1

            goal_msg = FollowJointTrajectory.Goal()
            goal_msg.trajectory.joint_names = self.joint_names
            goal_msg.trajectory.points = [traj_point]

            self.action_client.send_goal_async(goal_msg)
            self.get_logger().info(f"🦾 {joint_name} → {math.degrees(new_positions[idx]):.1f}도 명령 전송")

        except Exception as e:
            self.get_logger().error(f"❌ MQTT 메시지 처리 중 오류: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = MqttMotorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

