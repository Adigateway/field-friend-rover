from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import TimerAction, IncludeLaunchDescription, ExecuteProcess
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
        package='camera_node',
        executable='camera_publisher',
        name='camera_publisher',
        output='screen',
        parameters=[{'device': 0, 'fps': 15}]
    )

    camera_bridge_node = Node(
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

    return LaunchDescription([
        web_app,
        robot_brain_node,
        gps_node,
        wifi_node,
        delayed_odrive,
        camera_node,
        camera_bridge_node,
        rosbridge_launch,
    ])
