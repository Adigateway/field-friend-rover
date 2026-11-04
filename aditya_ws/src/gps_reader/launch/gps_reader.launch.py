from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='gps_reader',
            executable='gps_reader_node',
            name='gps_reader',
            output='screen',
            parameters=[],
        ),
    ])
