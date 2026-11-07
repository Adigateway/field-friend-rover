#!/usr/bin/env python3
"""
The vineyard mission as a ROS 2 node: drives the whole route by itself, switching between
row following, obstacle stops and A* headland turns (see mission.py / runner.py).

  ros2 run vineyard_nav mission --ros-args -p vineyard:=home
  ros2 service call /mission/start  std_srvs/srv/Trigger
  ros2 service call /mission/pause  std_srvs/srv/Trigger
  ros2 service call /mission/resume std_srvs/srv/Trigger     (also: retry after a failure)
  ros2 service call /mission/stop   std_srvs/srv/Trigger
  ros2 service call /mission/detour std_srvs/srv/Trigger     blocked in an alley: go around (A*)
  ros2 service call /mission/skip   std_srvs/srv/Trigger     ... skip this alley (back at the end)
  ros2 service call /mission/wait   std_srvs/srv/Trigger     ... wait for it to go away
  ros2 topic echo /mission/status                              (JSON)

Works the same against vineyard_sim's sim_node (ros2 launch vineyard_sim sim.launch.py) and
the real rover (fieldfriend.launch.py + a LiDAR on /scan).

  subscribes  /scan (sensor_msgs/LaserScan), /odom (nav_msgs/Odometry),
              /fix (sensor_msgs/NavSatFix), /emergency_stop (std_msgs/Bool)
  publishes   /cmd_vel (geometry_msgs/Twist) while running, /mission/status (std_msgs/String, 2 Hz)
  parameters  vineyard (file name in /root/aditya_ws/vineyards or a path), alleys (0 = all),
              outer (false), laser_x (0.3 m), autostart (false),
              detour ('ask' | 'auto' | 'off': when blocked in an alley)
"""
import json
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, NavSatFix, NavSatStatus
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from vineyard_nav import vineyard_file
from vineyard_nav.row_detect import scan_to_points
from vineyard_nav.runner import MissionRunner


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MissionNode(Node):
    def __init__(self):
        super().__init__('vineyard_mission')
        p = self.declare_parameter
        name = p('vineyard', 'vineyard').value
        path = vineyard_file.vineyard_path(name)
        spec = vineyard_file.load(path)
        alleys = int(p('alleys', 0).value) or None
        self.laser_x = float(p('laser_x', 0.3).value)
        self.runner = MissionRunner(spec, alleys=alleys, include_outer=bool(p('outer', False).value),
                                    detour=p('detour', 'ask').value)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/mission/status', 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(NavSatFix, '/fix', self._on_fix, 10)
        self.create_subscription(Bool, '/emergency_stop', self._on_estop, 10)
        for cmd in ('start', 'pause', 'resume', 'stop'):
            self.create_service(Trigger, f'/mission/{cmd}', self._service(cmd))
        for choice in ('detour', 'skip', 'wait'):           # answers when blocked in an alley
            self.create_service(Trigger, f'/mission/{choice}', self._answer(choice))
        self.create_timer(0.1, self._watchdog)
        self.create_timer(0.5, self._publish_status)
        self._last_events = 0
        self.get_logger().info(f'Vineyard "{spec.get("name")}" ({len(spec["rows"])} rows) from {path}. '
                               'Start: ros2 service call /mission/start std_srvs/srv/Trigger')
        if bool(p('autostart', False).value):
            self.runner.start()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _service(self, cmd):
        def handler(request, response):
            ok, msg = getattr(self.runner, cmd)()
            if cmd in ('pause', 'stop'):
                self.cmd_pub.publish(Twist())
            response.success, response.message = ok, msg
            self.get_logger().info(f'/mission/{cmd}: {msg}')
            return response
        return handler

    def _answer(self, choice):
        def handler(request, response):
            ok, msg = self.runner.answer(choice)
            response.success, response.message = ok, msg
            self.get_logger().info(f'/mission/{choice}: {msg}')
            return response
        return handler

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        self.runner.on_odom(msg.pose.pose.position.x, msg.pose.pose.position.y,
                            yaw_from_quaternion(q), self.now())

    def _on_fix(self, msg):
        if msg.status.status < NavSatStatus.STATUS_FIX or not math.isfinite(msg.latitude):
            return
        # precise = RTK fixed. gps_reader puts the typical accuracy into the covariance (NavSatFix
        # has no status for RTK float); without a covariance, fall back to the RTK status.
        if msg.position_covariance_type != NavSatFix.COVARIANCE_TYPE_UNKNOWN:
            precise = math.sqrt(max(msg.position_covariance[0], 0.0)) <= 0.05
        else:
            precise = msg.status.status >= NavSatStatus.STATUS_GBAS_FIX
        self.runner.on_gps(msg.latitude, msg.longitude, precise, self.now())

    def _on_estop(self, msg):
        was = self.runner.state
        self.runner.on_estop(msg.data, self.now())
        if self.runner.state != was:
            self.cmd_pub.publish(Twist())
            self.get_logger().warn('E-stop: mission paused. Resume with /mission/resume once released.')

    def _on_scan(self, msg):
        pts = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment, self.laser_x, msg.range_max)
        was = self.runner.state
        v, w = self.runner.on_scan(pts, self.now())
        if self.runner.state == 'running' or was == 'running':
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = v, w
            self.cmd_pub.publish(cmd)
        self._log_events()

    def _watchdog(self):
        if self.runner.check_sensors(self.now()):
            self.cmd_pub.publish(Twist())

    def _log_events(self):
        m = self.runner.mission
        if m is None:
            return
        for t, text in m.log[self._last_events:]:
            (self.get_logger().warn if text.startswith(('FAILED', 'Blocked')) else self.get_logger().info)(text)
            if text.startswith('Blocked'):
                opts = m.question['options'] if m.question else []
                self.get_logger().warn('Answer with: ' + ', '.join(
                    f'ros2 service call /mission/{o} std_srvs/srv/Trigger' for o in opts))
        self._last_events = len(m.log)

    def _publish_status(self):
        self.status_pub.publish(String(data=json.dumps(self.runner.status())))


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
