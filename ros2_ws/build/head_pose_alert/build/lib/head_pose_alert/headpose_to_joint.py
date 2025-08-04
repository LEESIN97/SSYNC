#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import Float32MultiArray
from trajectory_msgs.msg import JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory
import math
from rclpy.qos import qos_profile_sensor_data

class HeadposeToJointNode(Node):
    def __init__(self):
        super().__init__('headpose_to_joint_node')

        # ROS 2 action client
        self.action_client = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')

        # Wait for action server
        self.action_client.wait_for_server()

        # Subscribe to RPY input
        self.create_subscription(Float32MultiArray, '/headpose/rpy', self.headpose_callback, qos_profile_sensor_data)

        self.get_logger().info('Headpose to JointPosition node started.')

    def headpose_callback(self, msg: Float32MultiArray):
        if len(msg.data) < 3:
            self.get_logger().warn('Received RPY data has fewer than 3 elements.')
            return

        # Convert to radians
        roll = math.radians(msg.data[0])
        pitch = math.radians(msg.data[1])
        yaw = math.radians(msg.data[2])

        # Simple mapping to joint positions
        joint_positions = [
            self.clamp(yaw * 0.5, -1.5, 1.5),
            self.clamp(-pitch * 0.5, -1.0, 1.0),
            self.clamp(pitch * 0.3, -1.2, 1.2),
            self.clamp(roll * 0.5, -1.8, 1.8),
        ]

        # Create trajectory point
        traj_point = JointTrajectoryPoint()
        traj_point.positions = joint_positions
        traj_point.time_from_start.sec = 1

        # Create goal message
        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']
        goal_msg.trajectory.points = [traj_point]

        # Send goal
        self.action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        self.get_logger().info(f"Sent joint trajectory: {joint_positions}")

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info(f"Feedback received")

    @staticmethod
    def clamp(val, min_val, max_val):
        return max(min(val, max_val), min_val)


def main(args=None):
    rclpy.init(args=args)
    node = HeadposeToJointNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

