from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='wifi_monitor',
            executable='wifi_monitor_node',
            name='wifi_monitor',
            output='screen',
        ),
    ])
