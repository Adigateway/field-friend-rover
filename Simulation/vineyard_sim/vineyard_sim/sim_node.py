#!/usr/bin/env python3
"""
The simulator as a ROS 2 node: it stands in for the motor driver, GPS reader, Robot Brain
and a LiDAR, with the same topics, so navigation nodes cannot tell it from the real rover.

  ros2 run vineyard_sim sim_node
  ros2 run vineyard_sim sim_node --ros-args -p vineyard:=/root/aditya_ws/vineyards/big.json -p gps_mode:=single

Do NOT run it together with fieldfriend.launch.py (both would publish /odom, /fix, ...).

  subscribes  /cmd_vel           geometry_msgs/Twist      (also from the web app joystick)
  publishes   /odom              nav_msgs/Odometry        20 Hz, frame odom → base_link (+ TF)
              /fix               sensor_msgs/NavSatFix    5 Hz, status like gps_reader
              /scan              sensor_msgs/LaserScan    10 Hz, frame laser
              /emergency_stop    std_msgs/Bool            5 Hz (toggle it in the viewer)
              /sim/ground_truth  nav_msgs/Odometry        true pose in vineyard metres (frame sim_world)
                                                          (for scoring only: real robots have no such thing)
  viewer      http://<host>:8090
"""
import math
import threading
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, NavSatFix, NavSatStatus
from std_msgs.msg import Bool

from vineyard_sim.sensors import QUALITY_SIGMA, QUALITY_STATUS
from vineyard_sim.server import SimServer
from vineyard_sim.sim import Simulation
from vineyard_sim.world import Vineyard, generate_spec, load_spec

try:
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
except ImportError:  # TF is optional
    TransformBroadcaster = StaticTransformBroadcaster = None


def quaternion(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


class SimNode(Node):
    def __init__(self):
        super().__init__('vineyard_sim')
        p = self.declare_parameter
        path = p('vineyard', '').value
        seed = int(p('seed', 1).value)
        spec = load_spec(path) if path else generate_spec(
            rows=int(p('rows', 8).value), length=float(p('length', 40.0).value),
            row_spacing=float(p('row_spacing', 2.2).value), heading=float(p('heading', 0.0).value))
        self.world = Vineyard(spec, seed=seed)
        self.sim = Simulation(self.world, seed=seed, gps_mode=p('gps_mode', 'rtk').value,
                              lidar=p('lidar', '360').value)          # '360' or 'mid70'
        self.publish_tf = bool(p('publish_tf', True).value)
        rate = float(p('rate', 50.0).value)
        port = int(p('http_port', 8090).value)

        self.lock = threading.Lock()
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.fix_pub = self.create_publisher(NavSatFix, '/fix', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.estop_pub = self.create_publisher(Bool, '/emergency_stop', 10)
        self.truth_pub = self.create_publisher(Odometry, '/sim/ground_truth', 10)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)

        self.tf = None
        if self.publish_tf and TransformBroadcaster:
            self.tf = TransformBroadcaster(self)
            self.static_tf = StaticTransformBroadcaster(self)
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = 'base_link'
            t.child_frame_id = 'laser'
            t.transform.translation.x = self.sim.lidar.mount_x
            t.transform.rotation.w = 1.0
            self.static_tf.sendTransform(t)

        self.sim.on_odom = self._pub_odom
        self.sim.on_gps = self._pub_fix
        self.sim.on_scan = self._pub_scan
        self._last = time.monotonic()
        self.create_timer(1.0 / rate, self._step)
        self.create_timer(0.2, self._slow)
        SimServer(self.sim, self.lock, port=port).start()
        self.get_logger().info(f'Vineyard "{self.world.name}" with {len(self.world.rows)} rows. '
                               f'Viewer: http://<this machine>:{port}')

    def _on_cmd(self, msg):
        with self.lock:
            self.sim.set_cmd(msg.linear.x, msg.angular.z, 'cmd_vel')

    def _step(self):
        now = time.monotonic()
        dt = min(0.1, now - self._last)
        self._last = now
        with self.lock:
            self.sim.step(dt)

    def _slow(self):
        with self.lock:
            estop = self.sim.estop
            x, y, yaw, v, w = self.sim.x, self.sim.y, self.sim.yaw, self.sim.v, self.sim.w
        self.estop_pub.publish(Bool(data=estop))
        m = Odometry()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'sim_world'
        m.child_frame_id = 'base_link'
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        q = quaternion(yaw)
        (m.pose.pose.orientation.x, m.pose.pose.orientation.y,
         m.pose.pose.orientation.z, m.pose.pose.orientation.w) = q
        m.twist.twist.linear.x, m.twist.twist.angular.z = v, w
        self.truth_pub.publish(m)

    # Called from inside sim.step (lock held)
    def _pub_odom(self, o):
        stamp = self.get_clock().now().to_msg()
        q = quaternion(o.yaw)
        m = Odometry()
        m.header.stamp = stamp
        m.header.frame_id = 'odom'
        m.child_frame_id = 'base_link'
        m.pose.pose.position.x, m.pose.pose.position.y = o.x, o.y
        (m.pose.pose.orientation.x, m.pose.pose.orientation.y,
         m.pose.pose.orientation.z, m.pose.pose.orientation.w) = q
        m.twist.twist.linear.x, m.twist.twist.angular.z = o.v, o.w
        self.odom_pub.publish(m)
        if self.tf:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = 'odom'
            t.child_frame_id = 'base_link'
            t.transform.translation.x, t.transform.translation.y = o.x, o.y
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = q
            self.tf.sendTransform(t)

    def _pub_fix(self, lat, lon, quality):
        m = NavSatFix()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'gps'
        m.status.status = QUALITY_STATUS[quality]
        m.status.service = NavSatStatus.SERVICE_GPS
        m.latitude, m.longitude, m.altitude = lat, lon, 0.0
        sigma = QUALITY_SIGMA[quality]                                  # same as gps_reader
        m.position_covariance = [sigma ** 2, 0.0, 0.0, 0.0, sigma ** 2, 0.0, 0.0, 0.0, (2 * sigma) ** 2]
        m.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        self.fix_pub.publish(m)

    def _pub_scan(self, ranges, lidar):
        m = LaserScan()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'laser'
        m.angle_min = lidar.angle_min
        m.angle_increment = lidar.increment
        m.angle_max = lidar.angle_min + lidar.increment * (lidar.beams - 1)
        m.scan_time = 1.0 / self.sim.p['lidar_rate']
        m.range_min, m.range_max = lidar.range_min, lidar.range_max
        m.ranges = [float(r) for r in ranges]
        self.scan_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = SimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
