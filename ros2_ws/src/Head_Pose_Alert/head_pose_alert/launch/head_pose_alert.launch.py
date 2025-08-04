import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    ld = LaunchDescription()

    config = os.path.join(
        get_package_share_directory('head_pose_alert'),
        'config',
        'params.yaml'
        )

# Node 1: head_pose_alert
    alert_node = Node(
        package='head_pose_alert',
        executable='head_pose_alert',
        name='head_pose_alert',
        output='screen',
        parameters=[config]
    )

    # Node 2: headpose_to_joint
    control_node = Node(
        package='head_pose_alert',
        executable='headpose_to_joint',
        name='headpose_to_joint',
        output='screen'
    )
    
    mqtt_node = Node(
        package='head_pose_alert',
        executable='mqtt_motor_node',
        name='mqtt_motor_node',
        output='screen'
    )


    ld.add_action(alert_node)
    ld.add_action(control_node)
    ld.add_action(mqtt_node)
    return ld

