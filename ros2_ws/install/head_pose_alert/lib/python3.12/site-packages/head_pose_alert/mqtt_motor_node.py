import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from control_msgs.msg import GripperCommand as GripperCommandMsg
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState

import paho.mqtt.client as mqtt
import threading
import math
import json
import time
import serial

JOINT_MAP = {
    '11': 'joint1',
    '12': 'joint2',
    '13': 'joint3',
    '14': 'joint4',
    '15': 'gripper_left_joint'
}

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
    'gripper_left_joint': (-0.05, 0.05)
}


class MqttPoseAndMotorNode(Node):
    def __init__(self):
        super().__init__('mqtt_motor_node')

        self.joint_names = ['gripper_left_joint', 'joint1', 'joint2', 'joint3', 'joint4']
        self.current_positions = [0.0] * 5
        self.joint_threads = {}
        self.stop_flags = {}
        self.last_brightness = 0.0
        self.last_light = False

        # ===== UART =====
        try:
            self.serial = serial.Serial('/dev/ttyTHS1', 115200, timeout=1)
            self.get_logger().info("📡 UART (/dev/ttyTHS1) 연결 성공")
        except Exception as e:
            self.get_logger().error(f"❌ UART 연결 실패: {e}")
            self.serial = None

        # ===== ROS =====
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)

        self.action_client = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.action_client.wait_for_server()

        self.gripper_action_client = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd')
        self.gripper_action_client.wait_for_server()

        # ===== MQTT =====
        self.mqtt_client = mqtt.Client()
        self.mqtt_client.on_connect = self.on_mqtt_connect
        self.mqtt_client.on_message = self.on_mqtt_message

        try:
            result = self.mqtt_client.connect("localhost", 1883, 60)
            self.get_logger().info(f"📡 MQTT connect() 결과: {result}")
            self.mqtt_client.loop_start()

            for i in range(30):
                if self.mqtt_client.is_connected():
                    self.get_logger().info("✅ MQTT 연결 완료 (loop 작동 중)")
                    break
                time.sleep(0.1)
            else:
                self.get_logger().error("❌ MQTT 연결 실패 (Timeout)")
        except Exception as e:
            self.get_logger().error(f"❌ MQTT 연결 중 예외 발생: {e}")

        # ⏲️ 주기적인 UART 센서 데이터 수신 타이머 (5초 간격)
        self.create_timer(5.0, self.periodic_uart_publish)

    # ---------- helpers ----------
    @staticmethod
    def _as_float(x, default=0.0):
        try:
            if isinstance(x, list):
                x = x[0] if x else default
            return float(x)
        except Exception:
            return default

    @staticmethod
    def _as_int(x, default=0):
        try:
            if isinstance(x, list):
                x = x[0] if x else default
            return int(x)
        except Exception:
            try:
                return int(float(x))
            except Exception:
                return default

    # ---------- callbacks ----------
    def joint_state_callback(self, msg):
        name_to_index = {name: i for i, name in enumerate(msg.name)}
        for i, joint_name in enumerate(self.joint_names):
            if joint_name in name_to_index:
                self.current_positions[i] = msg.position[name_to_index[joint_name]]

    def on_mqtt_connect(self, client, userdata, flags, rc):
        self.get_logger().info(f"✅ MQTT on_connect 호출됨, rc: {rc}")
        if rc == 0:
            client.subscribe("/save")
            client.subscribe("/fast")
            self.get_logger().info("📡 Subscribed: /save, /fast")
            for joint_id in JOINT_MAP.keys():
                for direction in ['cw', 'ccw']:
                    topic = f"/motor/{joint_id}/{direction}"
                    client.subscribe(topic)
                    self.get_logger().info(f"📡 Subscribed: {topic}")
        else:
            self.get_logger().error(f"❌ MQTT 연결 실패 (rc={rc})")

    def on_mqtt_message(self, client, userdata, msg):
        topic = msg.topic.strip('/')
        try:
            if topic == "save":
                self.handle_save()
            elif topic == "fast":
                self.handle_fast(json.loads(msg.payload.decode()))
            elif topic.startswith("motor"):
                self.handle_motor_control(topic, json.loads(msg.payload.decode()))
            else:
                self.get_logger().warn(f"⚠️ Unknown topic: {topic}")
        except Exception as e:
            self.get_logger().error(f"❌ MQTT message error: {e}")

    # ---------- MQTT handlers ----------
    def handle_save(self):
        # 1) UART 읽기
        if self.serial:
            try:
                self.serial.reset_input_buffer()
                line = self.serial.readline().decode('utf-8').strip()
                if not line:
                    raise ValueError("빈 UART 라인")
                uart_data = json.loads(line)

                # light/brightness
                self.last_light = bool(uart_data.get("light", False))
                self.last_brightness = self._as_float(uart_data.get("brightness", 0.0))
                self.last_brightness = max(0.0, min(1.0, self.last_brightness))

                # 센서 값들 (이름 변형 허용)
                temperature = self._as_float(uart_data.get("temperature", 0.0))
                humidity = self._as_float(uart_data.get("humidity", uart_data.get("humid", 0.0)))
                co2 = self._as_int(uart_data.get("co2", 0))

                self.get_logger().info(
                    f"📥 UART 수신 - light:{self.last_light}, brightness:{self.last_brightness}, "
                    f"temp:{temperature}, humid:{humidity}, co2:{co2}"
                )

                # 2) 센서 MQTT 퍼블리시
                self.mqtt_client.publish("/temperature", json.dumps({"temperature": temperature}))
                self.mqtt_client.publish("/humid", json.dumps({"humid": humidity}))
                self.mqtt_client.publish("/co2", json.dumps({"co2": co2}))

            except Exception as e:
                self.get_logger().error(f"❌ UART 수신 실패: {e}")
                self.last_light = False
                self.last_brightness = 0.0
        else:
            self.get_logger().warn("⚠️ UART 연결이 없음")
            self.last_light = False
            self.last_brightness = 0.0

        # 3) 현재 포즈 MQTT 퍼블리시
        payload = {
            "light": self.last_light,
            "brightness": self.last_brightness,
            "joints": {
                '11': self.current_positions[1],
                '12': self.current_positions[2],
                '13': self.current_positions[3],
                '14': self.current_positions[4],
                '15': self.current_positions[0],
            }
        }
        mqtt_payload = json.dumps(payload)
        self.mqtt_client.publish("/pose", mqtt_payload)
        self.get_logger().info(f"📝 MQTT /pose 퍼블리시 완료: {mqtt_payload}")

    def periodic_uart_publish(self):
        if not self.serial:
            self.get_logger().warn("⚠️ [주기 UART] UART 연결이 없음")
            return

        try:
            self.serial.reset_input_buffer()
            line = self.serial.readline().decode('utf-8').strip()
            self.get_logger().info(f"📨 UART 수신 원본 라인: {line}")
            if not line:
                self.get_logger().warn("⚠️ [주기 UART] 빈 데이터 수신")
                return

            uart_data = json.loads(line)
            temperature = self._as_float(uart_data.get("temperature", 0.0))
            humidity = self._as_float(uart_data.get("humidity", uart_data.get("humid", 0.0)))
            co2 = self._as_int(uart_data.get("co2", 0))

            self.mqtt_client.publish("/temperature", json.dumps({"temperature": temperature}))
            self.mqtt_client.publish("/humid", json.dumps({"humid": humidity}))
            self.mqtt_client.publish("/co2", json.dumps({"co2": co2}))

            self.get_logger().info(
                f"📡 [주기 UART] temp:{temperature}, humid:{humidity}, co2:{co2} 퍼블리시 완료"
            )

        except Exception as e:
            self.get_logger().error(f"❌ [주기 UART] 예외 발생: {e}")

    def handle_fast(self, data):
        joint_values = data.get("joints", {})
        light = data.get("light", False)
        brightness_input = data.get("brightness", 0.0)

        if isinstance(brightness_input, list):
            brightness = brightness_input[0] if brightness_input else 0.0
        else:
            brightness = brightness_input
        try:
            brightness = max(0.0, min(1.0, float(brightness)))
        except:
            brightness = 0.0

        if self.serial:
            try:
                send_data = {
                    "light": light,
                    "brightness": brightness
                }
                self.serial.write((json.dumps(send_data) + "\n").encode('utf-8'))
                self.get_logger().info(f"📤 UART로 보냄: {send_data}")
            except Exception as e:
                self.get_logger().error(f"❌ UART 송신 실패: {e}")

        new_positions = self.current_positions.copy()
        for key, value in joint_values.items():
            joint_name = JOINT_MAP.get(str(key))
            if joint_name:
                idx = JOINT_INDEX[joint_name]
                new_positions[idx] = float(value)

        arm_positions = new_positions[1:]
        traj_point = JointTrajectoryPoint()
        traj_point.positions = arm_positions
        traj_point.time_from_start = Duration(seconds=1.5).to_msg()

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory = JointTrajectory()
        goal_msg.trajectory.joint_names = self.joint_names[1:]
        goal_msg.trajectory.points = [traj_point]

        self.action_client.send_goal_async(goal_msg)
        self.get_logger().info(f"⚡ Fast move command (ARM): {arm_positions}")

        if '15' in joint_values:
            gripper_pos = new_positions[0]
            gripper_goal = GripperCommand.Goal()
            gripper_goal.command = GripperCommandMsg()
            gripper_goal.command.position = gripper_pos
            gripper_goal.command.max_effort = 0.0
            self.gripper_action_client.send_goal_async(gripper_goal)
            self.get_logger().info(f"🤏 Fast move command (Gripper): {gripper_pos}")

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
            delta *= -2

        self.get_logger().info(f"▶️ {joint_name} {direction} 시작")

        while not self.stop_flags.get(joint_name, False):
            new_positions = self.current_positions[:]
            new_value = new_positions[idx] + delta

            if not (limit_min <= new_value <= limit_max):
                self.get_logger().warn(f"🛑 {joint_name} 리미트 도달")
                break

            new_positions[idx] = new_value

            if joint_name == 'gripper_left_joint':
                gripper_goal = GripperCommand.Goal()
                gripper_goal.command = GripperCommandMsg()
                gripper_goal.command.position = new_value
                gripper_goal.command.max_effort = 0.0
                self.gripper_action_client.send_goal_async(gripper_goal)
                self.get_logger().info(f"🤏 연속 이동 (Gripper): {new_value}")
            else:
                traj_point = JointTrajectoryPoint()
                traj_point.positions = new_positions[1:]
                traj_point.time_from_start = Duration(seconds=0.3).to_msg()

                goal_msg = FollowJointTrajectory.Goal()
                goal_msg.trajectory = JointTrajectory()
                goal_msg.trajectory.joint_names = self.joint_names[1:]
                goal_msg.trajectory.points = [traj_point]

                self.action_client.send_goal_async(goal_msg)
                self.get_logger().info(f"⚙️ 연속 이동 ({joint_name}): {new_positions[1:]}")

            time.sleep(0.3)

        self.get_logger().info(f"⏹️ {joint_name} 동작 종료")


def main(args=None):
    rclpy.init(args=args)
    node = MqttPoseAndMotorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
