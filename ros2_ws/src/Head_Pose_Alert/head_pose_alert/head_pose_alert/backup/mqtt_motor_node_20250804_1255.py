#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState

import paho.mqtt.client as mqtt
import math
import json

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

        print("🚨 [DEBUG] MqttMotorNode 생성자 진입")

        self.joint_positions = [0.0] * 4
        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']

        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        print("🚨 [DEBUG] joint_states 구독 등록 완료")

        self.action_client = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        print("🚨 [DEBUG] 액션 클라이언트 생성 완료")

        if not self.action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("❌ 액션 서버를 찾을 수 없습니다.")
            print("❌ [DEBUG] 액션 서버 연결 실패로 return")
            return

        print("✅ [DEBUG] 액션 서버 연결 성공")

        # MQTT 설정
        self.mqtt_client = mqtt.Client()
        self.mqtt_client.on_connect = self.on_mqtt_connect
        self.mqtt_client.on_message = self.on_mqtt_message
        print("🚨 [DEBUG] MQTT 콜백 등록 완료")

        self.mqtt_client.connect("localhost", 1883, 60)
        print("🚨 [DEBUG] MQTT connect 호출 완료")

        self.mqtt_client.loop_start()
        print("🚨 [DEBUG] MQTT loop_start 실행됨")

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
        print(f"🔌 [DEBUG] MQTT on_connect 호출됨: rc={rc}")
        if rc == 0:
            self.get_logger().info("✅ MQTT 연결 성공")
        else:
            self.get_logger().error(f"❌ MQTT 연결 실패: rc={rc}")
            return

        for joint_id in JOINT_MAP.keys():
            for direction in ['cw', 'ccw']:
                topic = f"/motor/{joint_id}/{direction}"
                client.subscribe(topic)
                self.get_logger().info(f"📡 구독: {topic}")

        print("📡 [DEBUG] MQTT 토픽 구독 완료")


    def on_mqtt_message(self, client, userdata, msg):
        print(f"📨 [DEBUG] MQTT 메시지 수신됨: topic={msg.topic}, payload={msg.payload}")
        self.get_logger().info(f"📨 MQTT 수신: {msg.topic} → {msg.payload.decode()}")

        try:
            payload = json.loads(msg.payload.decode())
            action = payload.get("action", "").lower()

        # ------------------------------
        # /motor/stop 처리
        # ------------------------------
            if msg.topic.strip() == "/motor/stop" and action == "stop":
                joint_id = payload.get("id")
                if joint_id not in JOINT_MAP:
                    self.get_logger().warn("❌ 잘못된 joint_id (stop 명령)")
                    return

                joint_name = JOINT_MAP[joint_id]
                idx = JOINT_INDEX[joint_name]

            # 조인트 제한 범위 체크
                pos = self.joint_positions[idx]
                min_limit, max_limit = JOINT_LIMITS[joint_name]
                if pos <= min_limit or pos >= max_limit:
                    self.get_logger().warn(f"⛔ {joint_name} 제한에 도달하여 정지 명령 무시됨")
                    return

                traj_point = JointTrajectoryPoint()
                traj_point.positions = self.joint_positions[:]
                traj_point.time_from_start.sec = 1

                goal_msg = FollowJointTrajectory.Goal()
                goal_msg.trajectory.joint_names = self.joint_names
                goal_msg.trajectory.points = [traj_point]

                self.action_client.send_goal_async(goal_msg)
                self.get_logger().info(f"🛑 {joint_name} 정지 명령 실행 (현재 위치 유지)")
                return

        # ------------------------------
        # /motor/<id>/<direction> 처리
        # ------------------------------
            topic_parts = msg.topic.strip('/').split('/')
            if len(topic_parts) != 3:
                self.get_logger().warn("❌ 잘못된 토픽 형식")
                return

            joint_id, direction = topic_parts[1], topic_parts[2].lower()
            if joint_id not in JOINT_MAP or direction not in ['cw', 'ccw']:
                self.get_logger().warn("❌ 잘못된 joint_id 또는 direction")
                return

            if action != "start":
                self.get_logger().info("ℹ️ action이 start가 아니므로 무시됨")
                return

            joint_name = JOINT_MAP[joint_id]
            idx = JOINT_INDEX[joint_name]
            limit_min, limit_max = JOINT_LIMITS[joint_name]
            current_pos = self.joint_positions[idx]

        # 다음 위치 계산
            delta = math.radians(10)
            if direction == 'ccw':
                delta *= -1
            target_pos = current_pos + delta

        # 제한 체크
            if target_pos < limit_min or target_pos > limit_max:
                self.get_logger().warn(f"⛔ {joint_name} 제한 도달로 이동 중단됨 ({math.degrees(target_pos):.1f}도)")

            # 정지 명령
                traj_point = JointTrajectoryPoint()
                traj_point.positions = self.joint_positions[:]
                traj_point.time_from_start.sec = 1

                goal_msg = FollowJointTrajectory.Goal()
                goal_msg.trajectory.joint_names = self.joint_names
                goal_msg.trajectory.points = [traj_point]

                self.action_client.send_goal_async(goal_msg)
                self.get_logger().info(f"🛑 {joint_name} 제한 도달로 정지")
                return

        # 이동 명령 실행
            new_positions = self.joint_positions[:]
            new_positions[idx] = self.clamp(target_pos, limit_min, limit_max)

            traj_point = JointTrajectoryPoint()
            traj_point.positions = new_positions
            traj_point.time_from_start.sec = 1

            goal_msg = FollowJointTrajectory.Goal()
            goal_msg.trajectory.joint_names = self.joint_names
            goal_msg.trajectory.points = [traj_point]

            self.action_client.send_goal_async(goal_msg)
            self.get_logger().info(f"🦾 {joint_name} → {math.degrees(new_positions[idx]):.1f}도 이동 명령 실행")

        except Exception as e:
            self.get_logger().error(f"❌ MQTT 메시지 처리 중 오류: {e}")
            print(f"❌ [DEBUG] 예외 발생: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = MqttMotorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("🛑 [DEBUG] KeyboardInterrupt 발생, 노드 종료")
    node.destroy_node()
    rclpy.shutdown()
    print("✅ [DEBUG] 노드 종료 완료")

if __name__ == '__main__':
    main()

