#!/usr/bin/env python3
"""
"Vineyard navigation" mode on the rover (vineyard_mode.py): record a route with GPS waypoints
in the control app, then drive it with the whole vineyard mission (GPS to reach each alley,
LiDAR row following, A* headland turns, A* detour / skip / wait, obstacle stop).

  ros2 launch vineyard_nav vineyard.launch.py
  (needs fieldfriend.launch.py running: motors, GPS, e-stop, and a LiDAR on /scan)

Open the control app (http://<rover>:8080) and choose "Vineyard navigation". The page talks
to this node's HTTP API on `port` (8096, see vineyard_web.py).

  subscribes  /scan (LaserScan), /odom (Odometry), /fix (NavSatFix), /emergency_stop (Bool)
  publishes   /cmd_vel (Twist), only while the route is running; zeros when it stops/pauses
  parameters  laser_x, laser_y (m, LiDAR position from the rover centre, left = +),
              laser_yaw_deg, routes (folder, /root/aditya_ws/vineyard_routes), port (8096),
              alley_width (2.2 m), headland_offset (2.0 m), average_seconds (3 s),
              detour ('ask' | 'auto' | 'off'), require_page (true: pauses when the page is closed)

Nothing moves until Run navigation is pressed. While recording, this node sends nothing: the
operator drives with the app's keys (rosbridge).
"""
import math
import threading

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, NavSatFix, NavSatStatus
from std_msgs.msg import Bool

from vineyard_nav import recorded_route
from vineyard_nav.row_detect import scan_to_points
from vineyard_nav.vineyard_mode import DEFAULTS, VineyardMode
from vineyard_nav.vineyard_web import VineyardWeb


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def fix_quality(msg):
    """'rtk_fixed' | 'rtk_float' | 'single' from a NavSatFix. gps_reader puts the typical
    accuracy of the GGA quality into the covariance (RTK fixed 2 cm, float 30 cm, DGPS 0.8 m,
    GPS 1.5 m); without one, fall back to the status (RTK fixed and float are both GBAS)."""
    if msg.position_covariance_type != NavSatFix.COVARIANCE_TYPE_UNKNOWN:
        sigma = math.sqrt(max(msg.position_covariance[0], 0.0))
        return 'rtk_fixed' if sigma <= 0.05 else 'rtk_float' if sigma <= 0.5 else 'single'
    return 'rtk_fixed' if msg.status.status >= NavSatStatus.STATUS_GBAS_FIX else 'single'


class VineyardNode(Node):
    def __init__(self):
        super().__init__('vineyard_mode')

        def p(name, default):           # "0" and "0.0" both work (ROS would reject an int)
            return self.declare_parameter(name, default, ParameterDescriptor(dynamic_typing=True))
        self.laser = (float(p('laser_x', 0.3).value), float(p('laser_y', -0.3).value))
        self.laser_yaw = math.radians(float(p('laser_yaw_deg', 0.0).value))
        route_dir = str(p('routes', recorded_route.ROUTE_DIR).value)
        port = int(p('port', 8096).value)
        params = {k: float(p(k, DEFAULTS[k]).value) for k in ('alley_width', 'headland_offset', 'average_seconds')}
        params['detour'] = str(p('detour', DEFAULTS['detour']).value)
        self.lock = threading.Lock()
        self.mode = VineyardMode(route_dir=route_dir, require_heartbeat=bool(p('require_page', True).value),
                                 **params)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan, 1)   # only the newest scan
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(NavSatFix, '/fix', self._on_fix, 10)
        self.create_subscription(Bool, '/emergency_stop', self._on_estop, 10)
        self.create_timer(0.05, self._watchdog)
        self.was = 'recording'
        self._mission, self._last_events = None, 0
        VineyardWeb(self.mode, self.lock, self.now, port=port, on_stop=self._send_zero,
                    info={'laser': [round(self.laser[0], 3), round(self.laser[1], 3)], 'source': 'rover'}).start()
        self.get_logger().info(f'Vineyard navigation ready: control app (port 8080) -> "Vineyard navigation" '
                               f'(API on port {port}). Routes in {route_dir}. '
                               f'LiDAR at x={self.laser[0]} m, y={self.laser[1]} m.')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _send_zero(self):
        for _ in range(3):
            self.cmd_pub.publish(Twist())

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        with self.lock:
            self.mode.on_odom(msg.pose.pose.position.x, msg.pose.pose.position.y, yaw_from_quaternion(q), self.now())

    def _on_fix(self, msg):
        if msg.status.status < NavSatStatus.STATUS_FIX or not math.isfinite(msg.latitude):
            return
        with self.lock:
            self.mode.on_gps(msg.latitude, msg.longitude, fix_quality(msg), self.now())

    def _on_estop(self, msg):
        with self.lock:
            was = self.mode.navigating and self.mode.state == 'running'
            self.mode.on_estop(msg.data, self.now())
            now_running = self.mode.state == 'running'
        if was and not now_running:
            self._send_zero()
        self._report()

    def _on_scan(self, msg):
        pts = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment, self.laser[0],
                             msg.range_max, mount_y=self.laser[1], mount_yaw=self.laser_yaw)
        with self.lock:
            was = self.mode.state
            v, w = self.mode.on_scan(pts, self.now())
            running = self.mode.state == 'running'
        if running:
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = v, w
            self.cmd_pub.publish(cmd)
        elif was == 'running':
            self._send_zero()
        self._report()

    def _watchdog(self):
        with self.lock:
            zero = self.mode.check(self.now())
        if zero:
            self._send_zero()
        self._report()

    def _report(self):
        with self.lock:
            state, msg = self.mode.state, self.mode.message
            m = self.mode.runner.mission if self.mode.runner else None
            if m is not self._mission:                   # a new route was started
                self._mission, self._last_events = m, 0
            events = [] if m is None else m.log[self._last_events:]
            self._last_events = 0 if m is None else len(m.log)
        for _, text in events:
            (self.get_logger().warn if text.startswith(('FAILED', 'Blocked')) else self.get_logger().info)(text)
        if state != self.was:
            if state == 'running':
                self.get_logger().info('RUNNING the route')
            elif self.was == 'running':
                self._send_zero()
                self.get_logger().warn(f'{state.upper()}: {msg}')
            self.was = state


def main(args=None):
    rclpy.init(args=args)
    node = VineyardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():          # after Ctrl+C ROS may already be shut down: nothing can be sent then
            try:
                node._send_zero()
            except Exception:   # noqa: BLE001
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
