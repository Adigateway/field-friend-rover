from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import TimerAction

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


    odrive_node = Node(
        package='odrive_motor_control',
        executable='odrive_motor_controller',
        name='odrive_driver',
        output='screen'
    )

    # Delay ODrive startup (USB stability)
    delayed_odrive = TimerAction(
        period=5.0,
        actions=[odrive_node]
    )

    return LaunchDescription([
        gps_node,
        wifi_node,
        delayed_odrive
    ])
