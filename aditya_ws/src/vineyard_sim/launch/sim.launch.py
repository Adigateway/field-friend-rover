"""Simulator + rosbridge (so the web app joystick and plot pages work against the simulator).

  ros2 launch vineyard_sim sim.launch.py
  ros2 launch vineyard_sim sim.launch.py vineyard:=/root/aditya_ws/vineyards/big.json gps_mode:=single
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [DeclareLaunchArgument('vineyard', default_value=''),
            DeclareLaunchArgument('gps_mode', default_value='rtk'),
            DeclareLaunchArgument('seed', default_value='1')]
    sim = Node(package='vineyard_sim', executable='sim_node', name='vineyard_sim', output='screen',
               parameters=[{'vineyard': LaunchConfiguration('vineyard'),
                            'gps_mode': LaunchConfiguration('gps_mode'),
                            'seed': LaunchConfiguration('seed')}])
    rosbridge = Node(package='rosbridge_server', executable='rosbridge_websocket',
                     name='rosbridge_websocket', output='screen', parameters=[{'port': 9090}])
    return LaunchDescription(args + [sim, rosbridge])
