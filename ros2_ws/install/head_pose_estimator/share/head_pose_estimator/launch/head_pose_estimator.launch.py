from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='head_pose_estimator',
            executable='head_pose_node',
            name='head_pose_estimator',
            output='screen',
            parameters=[],
            remappings=[],
        )
    ])

