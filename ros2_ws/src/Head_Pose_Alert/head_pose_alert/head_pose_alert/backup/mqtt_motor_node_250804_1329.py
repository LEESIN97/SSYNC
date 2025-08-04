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
import time
from threading import Thread, Event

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

        self.joint_positions = [0.0] * 4
        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']
        self.joint_threads = {}
        self.joint_stoppers = {}

        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)

        self.action_client = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        if not self.action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("❌ 액션 서버를 찾을 수 없습니다.")
            return

        self.mqtt_client = mqtt.Client()
        self.mqtt_client.on_connect = self.on_mqtt_connect
        self.mqtt_client.on_message = self.on_mqtt_message
        self.mqtt_client.connect("localhost", 1883, 60)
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

    def move_joint_continuously(self, joint_name: str, direction: str):
        idx = JOINT_INDEX[joint_name]
        limit_min, limit_max = JOINT_LIMITS[joint_name]
        stop_event = self.joint_stoppers[joint_name]

        delta = math.radians(5)
        if direction == 'ccw':
            delta *= -1

        while not stop_event.is_set():
            current_pos = self.joint_positions[idx]
            next_pos = current_pos + delta

            if next_pos < limit_min or next_pos > limit_max:
                self.get_logger().warn(f"⛔ {joint_name} 제한 도달, 연속 이동 중단")
                break

            new_positions = self.joint_positions[:]
            new_positions[idx] = self.clamp(next_pos, limit_min, limit_max)

            traj_point = JointTrajectoryPoint()
            traj_point.positions = new_positions
            traj_point.time_from_start.sec = 1

            goal_msg = FollowJointTrajectory.Goal()
            goal_msg.trajectory.joint_names = self.joint_names
            goal_msg.trajectory.points = [traj_point]

            self.action_client.send_goal_async(goal_msg)
            self.get_logger().info(f"🦾 {joint_name} → {math.degrees(next_pos):.1f}도 이동")

            # 🔁 빠르게 stop_event 확인
            for _ in range(10):  # 10 x 0.05 = 0.5초
                if stop_event.is_set():
                    break
                time.sleep(0.05)

        self.get_logger().info(f"🛑 {joint_name} 연속 동작 종료됨")

    def on_mqtt_connect(self, client, userdata, flags, rc):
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
        client.subscribe("/motor/stop")
        self.get_logger().info("📡 구독: /motor/stop")

    def on_mqtt_message(self, client, userdata, msg):
        try:
            payload = json.loads(msg.payload.decode())
            action = payload.get("action", "").lower()

            if msg.topic.strip() == "/motor/stop" and action == "stop":
                joint_id = payload.get("id")
                if joint_id not in JOINT_MAP:
                    self.get_logger().warn("❌ 잘못된 joint_id (stop)")
                    return

                joint_name = JOINT_MAP[joint_id]
                if joint_name in self.joint_stoppers:
                    self.joint_stoppers[joint_name].set()
                    self.get_logger().info(f"🛑 {joint_name} 정지 명령 수신")
                return

            topic_parts = msg.topic.strip('/').split('/')
            if len(topic_parts) != 3:
                return

            joint_id, direction = topic_parts[1], topic_parts[2].lower()
            if action != "start" or joint_id not in JOINT_MAP or direction not in ['cw', 'ccw']:
                return

            joint_name = JOINT_MAP[joint_id]

            if joint_name in self.joint_threads and self.joint_threads[joint_name].is_alive():
                self.get_logger().info(f"⚠️ {joint_name} 이미 동작 중")
                return

            stop_event = Event()
            self.joint_stoppers[joint_name] = stop_event

            t = Thread(target=self.move_joint_continuously, args=(joint_name, direction))
            t.start()
            self.joint_threads[joint_name] = t
            self.get_logger().info(f"🚀 {joint_name} 연속 이동 시작: {direction}")

        except Exception as e:
            self.get_logger().error(f"❌ MQTT 메시지 처리 오류: {e}")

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

