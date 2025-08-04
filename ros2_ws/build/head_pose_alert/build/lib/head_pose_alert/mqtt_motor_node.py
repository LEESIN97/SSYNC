import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState

import paho.mqtt.client as mqtt
import threading
import math
import json
import time

JOINT_MAP = {
    '11': 'joint1',
    '12': 'joint2',
    '13': 'joint3',
    '14': 'joint4',
}

JOINT_INDEX = {
    'joint1': 0,
    'joint2': 1,
    'joint3': 2,
    'joint4': 3,
}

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
        self.stop_flags = {}

        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)

        self.action_client = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.action_client.wait_for_server()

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

    def on_mqtt_connect(self, client, userdata, flags, rc):
        self.get_logger().info("✅ MQTT 연결 완료")
        for joint_id in JOINT_MAP.keys():
            for direction in ['cw', 'ccw']:
                topic = f"/motor/{joint_id}/{direction}"
                client.subscribe(topic)
                self.get_logger().info(f"📡 구독: {topic}")

    def on_mqtt_message(self, client, userdata, msg):
        try:
            payload = json.loads(msg.payload.decode())
            topic_parts = msg.topic.strip('/').split('/')

            if len(topic_parts) != 3:
                self.get_logger().warn("❌ 잘못된 토픽 형식")
                return

            joint_id, direction = topic_parts[1], topic_parts[2].lower()
            if joint_id not in JOINT_MAP or direction not in ['cw', 'ccw']:
                self.get_logger().warn("❌ 잘못된 joint_id 또는 direction")
                return

            joint_name = JOINT_MAP[joint_id]
            action = payload.get("action")

            # ✅ STOP 처리 추가
            if action == "stop":
                self.get_logger().info(f"🛑 {joint_name} stop 명령 수신 (토픽 기반)")
                self.stop_flags[joint_name] = True

                if joint_name in self.joint_threads and self.joint_threads[joint_name].is_alive():
                    self.joint_threads[joint_name].join()
                    self.get_logger().info(f"✅ {joint_name} 스레드 종료 완료")
                return

            if action != "start":
                return

            # START 처리
            self.stop_flags[joint_name] = False

            if joint_name in self.joint_threads and self.joint_threads[joint_name].is_alive():
                self.stop_flags[joint_name] = True
                self.joint_threads[joint_name].join()
                self.stop_flags[joint_name] = False

            thread = threading.Thread(target=self.move_motor_continuous, args=(joint_name, direction))
            self.joint_threads[joint_name] = thread
            thread.start()

        except Exception as e:
            self.get_logger().error(f"❌ MQTT 메시지 처리 중 오류: {e}")

    def move_motor_continuous(self, joint_name, direction):
        idx = JOINT_INDEX[joint_name]
        limit_min, limit_max = JOINT_LIMITS[joint_name]
        delta = math.radians(2)
        if direction == 'ccw':
            delta *= -1

        self.get_logger().info(f"▶️ {joint_name} {direction} 연속 동작 시작")

        while not self.stop_flags.get(joint_name, False):
            new_positions = self.joint_positions[:]
            new_value = new_positions[idx] + delta

            if not (limit_min <= new_value <= limit_max):
                self.get_logger().warn(f"🛑 {joint_name} 리미트 도달. 동작 중지")
                break

            new_positions[idx] = new_value

            if self.stop_flags.get(joint_name, False):
                break

            traj_point = JointTrajectoryPoint()
            traj_point.positions = new_positions
            traj_point.time_from_start.sec = 0
            traj_point.time_from_start.nanosec = 300_000_000

            goal_msg = FollowJointTrajectory.Goal()
            goal_msg.trajectory.joint_names = self.joint_names
            goal_msg.trajectory.points = [traj_point]

            self.action_client.send_goal_async(goal_msg)
            time.sleep(0.3)

        self.get_logger().info(f"⏹️ {joint_name} 동작 종료")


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

