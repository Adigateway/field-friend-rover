"""Vineyard navigation mode of the control app (record GPS waypoints, then drive the route with
GPS + LiDAR row following + A* turns). HTTP API on port 8096; the page is the control app's
"Vineyard navigation" mode (http://<rover>:8080).

  ros2 launch vineyard_nav vineyard.launch.py             (with indoor.launch.py, which converts the scan)
  ros2 launch vineyard_nav vineyard.launch.py scan:=true  (alone: also starts livox_to_scan)

fieldfriend.launch.py starts it together with the robot (vineyard:=false leaves it out). Needs
the robot itself (motors, GPS, e-stop) and the Mid-70 driver.

  laser_x / laser_y   where the Mid-70 sits: metres ahead of the rover centre / to its LEFT
                      (the defaults are the rover as of 2026-11-20: front right corner)
  routes              folder for the saved routes
  alley_width         m between two rows (used where only one alley was recorded)
  detour              blocked in an alley: 'ask' (the page asks), 'auto' or 'off' (only wait)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    defaults = {'laser_x': '0.3', 'laser_y': '-0.3', 'routes': '/root/aditya_ws/vineyard_routes', 'port': '8096',
                'alley_width': '2.2', 'headland_offset': '2.0', 'detour': 'ask', 'scan': 'false',
                'mount_height': '0.72', 'pitch_deg': '-1.2'}
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    a = {k: LaunchConfiguration(k) for k in defaults}
    to_scan = Node(package='vineyard_nav', executable='livox_to_scan', name='livox_to_scan', output='screen',
                   condition=IfCondition(a['scan']),
                   parameters=[{'mount_height': a['mount_height'], 'pitch_deg': a['pitch_deg'],
                                'min_height': 0.15, 'max_height': 1.2, 'range_max': 12.0}])
    node = Node(package='vineyard_nav', executable='vineyard_mode', name='vineyard_mode', output='screen',
                parameters=[{k: a[k] for k in ('laser_x', 'laser_y', 'routes', 'port', 'alley_width',
                                               'headland_offset', 'detour')}])
    return LaunchDescription(args + [to_scan, node])
