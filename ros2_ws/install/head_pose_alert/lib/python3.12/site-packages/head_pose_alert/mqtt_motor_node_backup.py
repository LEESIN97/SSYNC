import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
from std_msgs.msg import String

import paho.mqtt.client as mqtt
import threading
import math
import json
import time

# Correct mapping: MQTT ID -> Joint Name
JOINT_MAP = {
    '11': 'joint1',
    '12': 'joint2',
    '13': 'joint3',
    '14': 'joint4',
    '15': 'gripper_left_joint'
}

# Actual index in joint_states.msg.name
# joint_states.name = ['gripper_left_joint', 'joint1', 'joint2', 'joint3', 'joint4']
JOINT_INDEX = {
    'gripper_left_joint': 0,
    'joint1': 1,
    'joint2': 2,
    'joint3': 3,
    'joint4': 4
}

JOINT_LIMITS = {
    'joint1': (-3.14, 3.14),
    'joint2': (-2.61, 2.61),
    'joint3': (-2.36, 2.36),
    'joint4': (-3.14, 3.14),
    'gripper_left_joint': (-0.05, 0.05)  # Example limit for gripper
}


class MqttPoseAndMotorNode(Node):
    def __init__(self):
        super().__init__('mqtt_pose_and_motor_node')

        self.joint_names = ['gripper_left_joint', 'joint1', 'joint2', 'joint3', 'joint4']
        self.current_positions = [0.0] * 5
        self.joint_threads = {}
        self.stop_flags = {}

        self.pose_pub = self.create_publisher(String, '/pose', 10)
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)

        self.action_client = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.action_client.wait_for_server()

        self.mqtt_client = mqtt.Client()
        self.mqtt_client.on_connect = self.on_mqtt_connect
        self.mqtt_client.on_message = self.on_mqtt_message
        self.mqtt_client.connect("localhost", 1883, 60)
        self.mqtt_client.loop_start()

        self.get_logger().info("🚀 MQTT Pose + Motor Node Started")

    def joint_state_callback(self, msg):
        name_to_index = {name: i for i, name in enumerate(msg.name)}
        for i, joint_name in enumerate(self.joint_names):
            if joint_name in name_to_index:
                self.current_positions[i] = msg.position[name_to_index[joint_name]]

    def on_mqtt_connect(self, client, userdata, flags, rc):
        self.get_logger().info("✅ MQTT Connected")
        client.subscribe("/save")
        client.subscribe("/fast")
        self.get_logger().info("📡 Subscribed: /save, /fast")
        for joint_id in JOINT_MAP.keys():
            for direction in ['cw', 'ccw']:
                topic = f"/motor/{joint_id}/{direction}"
                client.subscribe(topic)
                self.get_logger().info(f"📡 Subscribed: {topic}")

    def on_mqtt_message(self, client, userdata, msg):
        topic = msg.topic.strip('/')
        try:
            if topic == "save":
                self.handle_save(json.loads(msg.payload.decode()))
            elif topic == "fast":
                self.handle_fast(json.loads(msg.payload.decode()))
            elif topic.startswith("motor"):
                self.handle_motor_control(topic, json.loads(msg.payload.decode()))
            else:
                self.get_logger().warn(f"⚠️ Unknown topic: {topic}")
        except Exception as e:
            self.get_logger().error(f"❌ MQTT message error: {e}")

    def handle_save(self, data):
        payload = {
            "light": data.get("light", False),
            "brightness": data.get("brightness", []),
            "joints": {
                '11': self.current_positions[1],  # joint1
                '12': self.current_positions[2],  # joint2
                '13': self.current_positions[3],  # joint3
                '14': self.current_positions[4],  # joint4
                '15': self.current_positions[0],  # gripper_left_joint
            }
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.pose_pub.publish(msg)
        self.get_logger().info(f"📝 Published to /pose: {msg.data}")

    def handle_fast(self, data):
        joint_values = data.get("joints", {})
        new_positions = self.current_positions.copy()

        for key, value in joint_values.items():
            joint_name = JOINT_MAP.get(str(key))
            if joint_name:
                idx = JOINT_INDEX[joint_name]
                new_positions[idx] = float(value)

        traj_point = JointTrajectoryPoint()
        traj_point.positions = new_positions
        traj_point.time_from_start = Duration(seconds=0.5).to_msg()

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory = JointTrajectory()
        goal_msg.trajectory.joint_names = self.joint_names
        goal_msg.trajectory.points = [traj_point]

        self.action_client.send_goal_async(goal_msg)
        self.get_logger().info(f"⚡ Fast move command: {new_positions}")

    def handle_motor_control(self, topic, payload):
        parts = topic.split('/')
        if len(parts) != 3:
            self.get_logger().warn("❌ Invalid motor topic format")
            return

        joint_id, direction = parts[1], parts[2].lower()
        if joint_id not in JOINT_MAP or direction not in ['cw', 'ccw']:
            self.get_logger().warn("❌ Invalid joint_id or direction")
            return

        joint_name = JOINT_MAP[joint_id]
        action = payload.get("action")

        if action == "stop":
            self.get_logger().info(f"🛑 Stop requested for {joint_name}")
            self.stop_flags[joint_name] = True
            if joint_name in self.joint_threads and self.joint_threads[joint_name].is_alive():
                self.joint_threads[joint_name].join()
                self.get_logger().info(f"✅ Thread stopped: {joint_name}")
            return

        if action != "start":
            return

        self.stop_flags[joint_name] = False
        if joint_name in self.joint_threads and self.joint_threads[joint_name].is_alive():
            self.stop_flags[joint_name] = True
            self.joint_threads[joint_name].join()
            self.stop_flags[joint_name] = False

        thread = threading.Thread(target=self.move_motor_continuous, args=(joint_name, direction))
        self.joint_threads[joint_name] = thread
        thread.start()

    def move_motor_continuous(self, joint_name, direction):
        idx = JOINT_INDEX[joint_name]
        limit_min, limit_max = JOINT_LIMITS[joint_name]
        delta = math.radians(2)
        if direction == 'ccw':
            delta *= -1

        self.get_logger().info(f"▶️ {joint_name} {direction} 시작")

        while not self.stop_flags.get(joint_name, False):
            new_positions = self.current_positions[:]
            new_value = new_positions[idx] + delta

            if not (limit_min <= new_value <= limit_max):
                self.get_logger().warn(f"🛑 {joint_name} 리미트 도달")
                break

            new_positions[idx] = new_value

            traj_point = JointTrajectoryPoint()
            traj_point.positions = new_positions
            traj_point.time_from_start = Duration(seconds=0.3).to_msg()

            goal_msg = FollowJointTrajectory.Goal()
            goal_msg.trajectory = JointTrajectory()
            goal_msg.trajectory.joint_names = self.joint_names
            goal_msg.trajectory.points = [traj_point]

            self.action_client.send_goal_async(goal_msg)
            time.sleep(0.3)

        self.get_logger().info(f"⏹️ {joint_name} 동작 종료")


def main(args=None):
    rclpy.init(args=args)
    node = MqttPoseAndMotorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

