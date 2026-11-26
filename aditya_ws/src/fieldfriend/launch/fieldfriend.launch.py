from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import (TimerAction, IncludeLaunchDescription, ExecuteProcess, DeclareLaunchArgument,
                            LogInfo)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.launch_description_sources import AnyLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    gps_node = Node(
        package='gps_reader',
        executable='gps_reader_node',
        name='gps_reader',
        output='screen'
    )

    wifi_node = Node(
        package='wifi_monitor',
        executable='wifi_monitor_node',
        name='wifi_monitor',
        output='screen'
    )

    # E-stop: reads the Robot Brain's buttons (Nano UART) and publishes /emergency_stop.
    # Started before the motor driver so the driver sees the e-stop state from the beginning.
    robot_brain_node = Node(
        package='robot_brain_bridge',
        executable='robot_brain_bridge',
        name='robot_brain_bridge',
        output='screen'
    )

    odrive_node = Node(
        package='odrive_motor_control',
        executable='odrive_motor_controller',
        name='odrive_driver',
        output='screen'
    )

    delayed_odrive = TimerAction(
        period=5.0,
        actions=[odrive_node]
    )

    camera_node = Node(
        condition=IfCondition(LaunchConfiguration('camera')),
        package='camera_node',
        executable='camera_publisher',
        name='camera_publisher',
        output='screen',
        parameters=[{'device': 0, 'fps': 15}]
    )

    camera_bridge_node = Node(
        condition=IfCondition(LaunchConfiguration('camera')),
        package='camera_node',
        executable='camera_bridge_node',
        name='camera_bridge_node',
        output='screen',
        parameters=[{
            'jpeg_quality':  60,
            'publish_fps':   10.0,
            'resize_width':  640,
            'resize_height': 480,
        }]
    )

    rosbridge_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('rosbridge_server'),
                'launch',
                'rosbridge_websocket_launch.xml'
            )
        ),
        launch_arguments={
            'port':    '9090',
            'address': '0.0.0.0',
        }.items()
    )

    # Serves the Flutter control app (web build in ~/aditya_ws/app_web) at http://<robot-ip>:8080
    web_app = ExecuteProcess(
        # access logs are discarded: when launch captures them, http.server aborts every request
        cmd=['bash', '-c', 'exec python3 -m http.server 8080 --directory /root/aditya_ws/app_web >/dev/null 2>&1'],
        output='screen'
    )

    # Autonomous mode (indoor test): Mid-70 driver + Livox->scan + corridor follower with its page
    # on port 8095, opened from the app's "🤖 Autonomous" button. It only listens until START is
    # pressed on that page. Each part lives in its own workspace in the container, so each is
    # started through its own setup.bash; if one isn't installed, the robot starts without it.
    # Switch off with:  ros2 launch .../fieldfriend.launch.py autonomy:=false
    # The vineyard navigation mode (record GPS waypoints, then drive the route: GPS + LiDAR rows +
    # A* turns) comes with it, API on port 8096, opened from the app's "Vineyard navigation" mode;
    # it only drives after "Run navigation". Leave just that one out with vineyard:=false.
    autonomy_arg = DeclareLaunchArgument('autonomy', default_value='true',
                                         description='start the autonomous modes (indoor, vineyard), idle until started')
    vineyard_arg = DeclareLaunchArgument('vineyard', default_value='true',
                                         description='start the vineyard navigation mode (needs autonomy:=true)')
    on = IfCondition(LaunchConfiguration('autonomy'))
    vineyard_on = IfCondition(PythonExpression(["'", LaunchConfiguration('autonomy'), "'.lower() == 'true' and '",
                                                LaunchConfiguration('vineyard'), "'.lower() == 'true'"]))
    livox_setup, nav_setup = '/root/livox_ws/install/setup.bash', '/root/sim_ws/install/setup.bash'
    autonomy = []
    if os.path.exists(livox_setup) and os.path.exists(nav_setup):
        autonomy = [
            ExecuteProcess(cmd=['bash', '-c', f'source {livox_setup} && exec ros2 launch livox_ros2_driver '
                                               'livox_lidar_launch.py'], output='screen', condition=on),
            TimerAction(period=4.0, actions=[ExecuteProcess(
                cmd=['bash', '-c', f'source {nav_setup} && exec ros2 launch vineyard_nav indoor.launch.py'],
                output='screen', condition=on)]),
            # uses the /scan that indoor.launch.py makes from the Mid-70 cloud
            TimerAction(period=6.0, actions=[ExecuteProcess(
                cmd=['bash', '-c', f'source {nav_setup} && exec ros2 launch vineyard_nav vineyard.launch.py'],
                output='screen', condition=vineyard_on)]),
        ]
    else:
        autonomy = [LogInfo(msg='Autonomous mode not installed (needs /root/livox_ws and /root/sim_ws): '
                                'manual control only.')]

    # The camera is off by default: the control page has no picture any more, and the stream
    # cost WiFi and rosbridge time that the drive commands need. On with camera:=true.
    camera_arg = DeclareLaunchArgument('camera', default_value='false',
                                       description='start the USB camera and its image bridge')

    return LaunchDescription([
        autonomy_arg,
        vineyard_arg,
        camera_arg,
        web_app,
        robot_brain_node,
        gps_node,
        wifi_node,
        delayed_odrive,
        camera_node,
        camera_bridge_node,
        rosbridge_launch,
    ] + autonomy)
