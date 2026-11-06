#!/usr/bin/env python3
"""
Row follower as a ROS 2 node: drives along the alley the rover is standing in, using the
LiDAR, until the rows end.

  ros2 run vineyard_nav row_follower
  ros2 service call /row_follower/start std_srvs/srv/Trigger
  ros2 service call /row_follower/stop  std_srvs/srv/Trigger

It is idle until started, stops on its own at the row end or when it loses the rows, and
pauses on /emergency_stop. Works the same against vineyard_sim's sim_node and the real rover.

  subscribes  /scan (sensor_msgs/LaserScan), /odom (nav_msgs/Odometry), /emergency_stop (std_msgs/Bool)
  publishes   /cmd_vel (geometry_msgs/Twist) while running
              /row_follower/status (std_msgs/String, JSON): state, offset, heading, rows seen ...
  parameters  speed (0.3), lookahead (1.5), alley_width (2.2), max_w (0.6), autostart (false)
"""
import json
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from vineyard_nav.row_detect import RowDetector, scan_to_points
from vineyard_nav.row_follow import RowFollower


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RowFollowerNode(Node):
    def __init__(self):
        super().__init__('row_follower')
        p = self.declare_parameter
        self.follower = RowFollower(
            RowDetector(alley_width=float(p('alley_width', 2.2).value)),
            speed=float(p('speed', 0.3).value), lookahead=float(p('lookahead', 1.5).value),
            max_w=float(p('max_w', 0.6).value))
        self.laser_x = float(p('laser_x', 0.3).value)   # m, LiDAR ahead of the rover centre
        self.running = bool(p('autostart', False).value)
        self.estop = False
        self.pose = None
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/row_follower/status', 10)
        self.create_subscription(LaserScan, '/scan', self._on_scan, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(Bool, '/emergency_stop', self._on_estop, 10)
        self.create_service(Trigger, '/row_follower/start', self._start)
        self.create_service(Trigger, '/row_follower/stop', self._stop)
        self.get_logger().info('Row follower ready. Start: ros2 service call /row_follower/start std_srvs/srv/Trigger')

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw_from_quaternion(q))

    def _on_estop(self, msg):
        self.estop = msg.data

    def _start(self, request, response):
        self.follower.reset()
        self.running = True
        response.success, response.message = True, 'Row following started'
        self.get_logger().info(response.message)
        return response

    def _stop(self, request, response):
        self.running = False
        self.cmd_pub.publish(Twist())
        response.success, response.message = True, 'Row following stopped'
        self.get_logger().info(response.message)
        return response

    def _on_scan(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t == 0.0:
            t = self.get_clock().now().nanoseconds * 1e-9
        pts = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment, self.laser_x, msg.range_max)
        v, w = self.follower.step(pts, t, self.pose)
        status = self.follower.status()
        status['running'] = self.running
        status['estop'] = self.estop
        self.status_pub.publish(String(data=json.dumps(status)))
        if not self.running:
            return
        if self.estop:
            v = w = 0.0
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = v, w
        self.cmd_pub.publish(cmd)
        if self.follower.state in ('row_end', 'lost'):
            self.running = False
            self.get_logger().info('Row end reached, stopped' if self.follower.state == 'row_end'
                                   else 'Lost the rows, stopped')


def main(args=None):
    rclpy.init(args=args)
    node = RowFollowerNode()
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
