from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='odrive_motor_control',
            executable='odrive_motor_controller',
            name='odrive_driver',
            output='screen',
            parameters=[
                {'max_linear_speed': 0.2},
                {'max_angular_speed': 0.5},
                {'wheel_base': 0.5},
                {'wheel_radius': 0.15},
            ]
        )
    ])
