#!/usr/bin/env python3
"""
Indoor test mode on the rover (corridor.py): follow the middle between two sides (chairs, boxes,
walls), or one side, go round obstacles with A*. Controlled from a web page: http://<rover>:8095

  ros2 launch vineyard_nav indoor.launch.py laser_x:=0.3 laser_y:=-0.3
  (needs the motor driver and the Robot Brain bridge running: fieldfriend.launch.py)

  subscribes  /scan (LaserScan, from livox_to_scan), /odom (Odometry), /emergency_stop (Bool)
  publishes   /cmd_vel (Twist), only while driving; zeros when it stops
  parameters  laser_x, laser_y (m, LiDAR position from the rover centre, left = +),
              laser_yaw_deg, rover_length, rover_width, speed, max_speed, wall_distance,
              safe_distance (m kept free beside the rover when going round obstacles, 0.15),
              port (8095), require_page (true: stops when the page is closed)

Nothing moves until START is pressed on the page. It stops on STOP (or Space), the e-stop, a
closed/hidden page, the end of the row, losing the rows, no scan or no odometry for 0.5 s,
or if the e-stop signal stops arriving. It never drives backwards and never faster than
max_speed (0.2 m/s).
"""
import math
import threading

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from vineyard_nav.corridor import DEFAULTS, CorridorRunner
from vineyard_nav.corridor_web import CorridorWeb
from vineyard_nav.row_detect import scan_to_points


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class CorridorNode(Node):
    def __init__(self):
        super().__init__('corridor')
        def p(name, default):           # "0" and "0.0" both work (ROS would reject an int)
            return self.declare_parameter(name, default, ParameterDescriptor(dynamic_typing=True))
        self.laser = (float(p('laser_x', 0.3).value), float(p('laser_y', 0.0).value))
        self.laser_yaw = math.radians(float(p('laser_yaw_deg', 0.0).value))
        params = {k: float(p(k, DEFAULTS[k]).value)
                  for k in ('rover_length', 'rover_width', 'speed', 'max_speed', 'wall_distance', 'spin_turn',
                            'safe_distance')}
        port = int(p('port', 8095).value)
        self.lock = threading.Lock()
        self.runner = CorridorRunner(require_heartbeat=bool(p('require_page', True).value),
                                     laser_x=self.laser[0], laser_y=self.laser[1], **params)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan, 1)   # only the newest scan
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(Bool, '/emergency_stop', self._on_estop, 10)
        self.create_timer(0.05, self._watchdog)
        self.was = 'stopped'
        CorridorWeb(self.runner, self.lock, self.now, port=port, on_stop=self._send_zero,
                    info={'laser': [round(self.laser[0], 3), round(self.laser[1], 3)],
                          'laser_yaw_deg': math.degrees(self.laser_yaw), 'fov_deg': 70.4,
                          'source': 'rover'}).start()
        self.get_logger().info(f'Indoor test mode ready: open http://<this rover>:{port} and press START. '
                               f'LiDAR at x={self.laser[0]} m, y={self.laser[1]} m; '
                               f'speed {params["speed"]} m/s (max {params["max_speed"]}).')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _send_zero(self):
        for _ in range(3):
            self.cmd_pub.publish(Twist())

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        with self.lock:
            self.runner.on_odom(msg.pose.pose.position.x, msg.pose.pose.position.y,
                                yaw_from_quaternion(q), self.now())

    def _on_estop(self, msg):
        with self.lock:
            self.runner.on_estop(msg.data, self.now())
        self._report()

    def _on_scan(self, msg):
        pts = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment, self.laser[0],
                             msg.range_max, mount_y=self.laser[1], mount_yaw=self.laser_yaw)
        with self.lock:
            was = self.runner.state
            v, w = self.runner.on_scan(pts, self.now())
            running = self.runner.state == 'running'
        if running:
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = v, w
            self.cmd_pub.publish(cmd)
        elif was == 'running':
            self._send_zero()
        self._report()

    def _watchdog(self):
        with self.lock:
            stopped_now = self.runner.check(self.now())
        if stopped_now:
            self._send_zero()
        self._report()

    def _report(self):
        with self.lock:
            state, reason = self.runner.state, self.runner.reason
        if state != self.was:
            if state == 'running':
                self.get_logger().info('STARTED')
            else:
                self._send_zero()
                self.get_logger().warn(f'STOPPED: {reason}')
            self.was = state


def main(args=None):
    rclpy.init(args=args)
    node = CorridorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._send_zero()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
