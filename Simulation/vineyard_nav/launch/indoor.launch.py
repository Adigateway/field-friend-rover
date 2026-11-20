"""Indoor test mode: Livox Mid-70 -> 2D scan -> corridor follower with its web page (port 8095).

  ros2 launch vineyard_nav indoor.launch.py

The defaults are the Field Friend as mounted on 2026-11-20: Mid-70 on the front right corner,
0.3 m ahead of the rover centre and 0.3 m to its right, 0.72 m above the floor, tilted 1.2° up
(height and tilt measured from the floor in the point cloud).

Start the Mid-70 driver first (it lives in its own workspace):
  source /root/livox_ws/install/setup.bash && ros2 launch livox_ros2_driver livox_lidar_launch.py
and the rover itself (motors, odometry, e-stop): fieldfriend.launch.py.

  laser_x / laser_y   where the Mid-70 sits: metres ahead of the rover centre / to its LEFT
                      (right = negative)
  mount_height        Mid-70 above the floor (m); pitch_deg if it is tilted down (+)
  rover_length / rover_width / speed (m/s, max 0.2) / wall_distance (one wall only)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    defaults = {'laser_x': '0.3', 'laser_y': '-0.3', 'mount_height': '0.72', 'pitch_deg': '-1.2',
                'rover_length': '1.0', 'rover_width': '0.7', 'speed': '0.15', 'wall_distance': '0.8',
                'port': '8095'}
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    a = {k: LaunchConfiguration(k) for k in defaults}
    to_scan = Node(package='vineyard_nav', executable='livox_to_scan', name='livox_to_scan', output='screen',
                   parameters=[{'mount_height': a['mount_height'], 'pitch_deg': a['pitch_deg'],
                                'min_height': 0.15, 'max_height': 1.2, 'range_max': 12.0}])
    corridor = Node(package='vineyard_nav', executable='corridor', name='corridor', output='screen',
                    parameters=[{k: a[k] for k in ('laser_x', 'laser_y', 'rover_length', 'rover_width',
                                                   'speed', 'wall_distance', 'port')}])
    return LaunchDescription(args + [to_scan, corridor])
