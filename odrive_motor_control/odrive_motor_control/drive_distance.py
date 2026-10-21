#!/usr/bin/env python3
"""
Drive straight for an exact distance using /odom, then stop.

  ros2 run odrive_motor_control drive_distance --ros-args -p distance:=0.2
  ros2 run odrive_motor_control drive_distance --ros-args -p distance:=-0.2   # back the same way

Parameters:
  distance  metres, signed (negative = backwards)
  speed     m/s, absolute (default 0.05)
  timeout   s; 0 = automatic (3 × expected time + 5 s)

Needs the odrive_motor_controller node running (it publishes /odom and listens to /cmd_vel).
"""
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

TOLERANCE = 0.005     # m — close enough to the target
MIN_SPEED = 0.03      # m/s — never crawl slower than this while approaching
SLOWDOWN_GAIN = 0.5   # 1/s — speed = gain × remaining distance near the target


class DriveDistance(Node):
    def __init__(self):
        super().__init__('drive_distance')
        self.distance = float(self.declare_parameter('distance', 0.0).value)
        self.speed = abs(float(self.declare_parameter('speed', 0.05).value))
        timeout = float(self.declare_parameter('timeout', 0.0).value)
        if timeout <= 0.0:
            timeout = abs(self.distance) / max(self.speed, 1e-3) * 3.0 + 5.0
        self.deadline = time.time() + timeout + 5.0   # + time to find /odom

        self.start = None   # (x, y, yaw) when the first /odom arrives
        self.pose = None
        self.done = False

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_timer(0.1, self._step)
        self.get_logger().info(
            f"Target {self.distance:+.3f} m at {self.speed:.3f} m/s (timeout {timeout:.0f} s)")

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
        if self.start is None:
            self.start = self.pose

    def travelled(self):
        """Signed distance along the starting heading."""
        x0, y0, yaw0 = self.start
        x, y, _ = self.pose
        return (x - x0) * math.cos(yaw0) + (y - y0) * math.sin(yaw0)

    def _step(self):
        if self.done:
            return
        if time.time() > self.deadline:
            self.get_logger().error("Timeout — stopping")
            return self.finish()
        if self.start is None:
            self.get_logger().info("Waiting for /odom …", throttle_duration_sec=2.0)
            return

        remaining = self.distance - self.travelled()
        if abs(remaining) <= TOLERANCE or remaining * self.distance < 0:
            self.get_logger().info(
                f"Done: travelled {self.travelled():+.3f} m (target {self.distance:+.3f} m)")
            return self.finish()

        cmd = Twist()
        speed = min(self.speed, max(MIN_SPEED, SLOWDOWN_GAIN * abs(remaining)))
        cmd.linear.x = math.copysign(speed, remaining)
        self.cmd_pub.publish(cmd)
        self.get_logger().info(
            f"travelled {self.travelled():+.3f} m, remaining {remaining:+.3f} m",
            throttle_duration_sec=1.0)

    def finish(self):
        self.done = True
        for _ in range(3):
            self.cmd_pub.publish(Twist())   # all zeros = explicit stop


def main(args=None):
    rclpy.init(args=args)
    node = DriveDistance()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.finish()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()  # Ctrl+C may already have shut the context down


if __name__ == '__main__':
    main()
