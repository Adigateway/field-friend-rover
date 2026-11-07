"""The vineyard mission node.

On the rover (with fieldfriend.launch.py running and a LiDAR publishing /scan):
  ros2 launch vineyard_nav mission.launch.py vineyard:=home
With the simulator instead of the rover:
  ros2 launch vineyard_sim sim.launch.py vineyard:=/root/aditya_ws/vineyards/home.json
  ros2 launch vineyard_nav mission.launch.py vineyard:=home
Then: ros2 service call /mission/start std_srvs/srv/Trigger
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [DeclareLaunchArgument('vineyard', default_value='vineyard'),
            DeclareLaunchArgument('alleys', default_value='0'),
            DeclareLaunchArgument('outer', default_value='false'),
            DeclareLaunchArgument('laser_x', default_value='0.3'),
            DeclareLaunchArgument('autostart', default_value='false'),
            DeclareLaunchArgument('detour', default_value='ask')]
    mission = Node(package='vineyard_nav', executable='mission', name='vineyard_mission', output='screen',
                   parameters=[{k: LaunchConfiguration(k) for k in
                                ('vineyard', 'alleys', 'outer', 'laser_x', 'autostart', 'detour')}])
    return LaunchDescription(args + [mission])
