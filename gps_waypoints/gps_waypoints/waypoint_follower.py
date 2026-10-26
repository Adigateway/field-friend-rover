#!/usr/bin/env python3
"""
Drive autonomously through recorded GPS waypoints.

  ros2 run gps_waypoints waypoint_follower --ros-args -p file:=square

Sequence:
  1. WAIT_FIX   wait for a GPS fix, average the start position while standing still
  2. CALIBRATE  drive `calib_distance` m straight ahead: the GPS displacement vs. the odometry
                displacement gives the robot's compass heading (no second antenna needed)
  3. TURN/DRIVE for each waypoint: turn on the spot towards it, then drive with steering
                corrections until it is within `tolerance` m
  4. DONE       stop

Position/heading estimate: odometry (smooth, accurate over short distances) rotated into the
GPS frame, continuously pulled towards the GPS position (gain `gps_gain`); the heading offset
is re-estimated on straight stretches of `heading_update_dist` m.

Safety: pauses on /emergency_stop or when the GPS fix is older than `fix_timeout` s; gives up
on a waypoint after a timeout; Ctrl+C sends a stop command.
"""
import math
import time
from collections import deque

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import Bool

from gps_waypoints.geo import load_waypoints, to_local, wrap


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class WaypointFollower(Node):
    def __init__(self):
        super().__init__('waypoint_follower')
        p = self.declare_parameter
        self.file = p('file', 'waypoints').value
        self.speed = float(p('speed', 0.3).value)                   # m/s while driving
        self.turn_speed = float(p('turn_speed', 0.5).value)         # rad/s max
        # creep forward while turning: an arc skids the tracks far less than turning on the spot
        self.turn_forward_speed = float(p('turn_forward_speed', 0.08).value)  # m/s
        self.tolerance = float(p('tolerance', 1.5).value)           # m, waypoint reached
        self.calib_distance = float(p('calib_distance', 3.0).value) # m, straight calibration drive
        self.gps_gain = float(p('gps_gain', 0.1).value)             # 0..1 per GPS fix
        self.heading_gain = float(p('heading_gain', 0.3).value)     # 0..1 per heading update
        self.heading_update_dist = float(p('heading_update_dist', 3.0).value)
        self.fix_timeout = float(p('fix_timeout', 2.0).value)
        self.steer_gain = float(p('steer_gain', 1.0).value)

        wps = load_waypoints(self.file)
        if not wps:
            raise RuntimeError(f'No waypoints in "{self.file}"')
        self.origin = (wps[0]['lat'], wps[0]['lon'])
        self.targets = [to_local(w['lat'], w['lon'], *self.origin) for w in wps]

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(NavSatFix, '/fix', self._on_fix, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(Bool, '/emergency_stop', self._on_estop, 10)

        self.fixes = deque(maxlen=50)   # (time, x, y) in local metres
        self.odom = None                # (x, y, yaw) raw odometry
        self.prev_odom = None
        self.estop = False

        # Estimate in the GPS (local ENU) frame
        self.pos = None                 # (x, y)
        self.heading_offset = None      # world_yaw = odom_yaw + offset
        self.snapshot = None            # (gps_xy, odom_xy) for heading re-estimation

        self.state = 'WAIT_FIX'
        self.state_start = time.monotonic()
        self.calib_start = None
        self.index = 0
        self.leg_deadline = None
        self.last_log = 0.0
        self.create_timer(0.1, self._step)
        self.get_logger().info(
            f'{len(self.targets)} waypoints loaded from "{self.file}": ' +
            ', '.join(f'({x:+.1f}, {y:+.1f})' for x, y in self.targets) + ' m (east, north of WP1)')

    # ── inputs ─────────────────────────────────────────────────────────────
    def _on_fix(self, msg):
        if msg.status.status < NavSatStatus.STATUS_FIX:
            return
        x, y = to_local(msg.latitude, msg.longitude, *self.origin)
        self.fixes.append((time.monotonic(), x, y))
        if self.pos is not None and self.state in ('TURN', 'DRIVE', 'PAUSE', 'DONE'):
            self.pos = (self.pos[0] + self.gps_gain * (x - self.pos[0]),
                        self.pos[1] + self.gps_gain * (y - self.pos[1]))

    def _on_odom(self, msg):
        o = msg.pose.pose
        self.odom = (o.position.x, o.position.y, yaw_from_quaternion(o.orientation))
        if self.prev_odom is not None and self.pos is not None and self.heading_offset is not None:
            dx, dy = self.odom[0] - self.prev_odom[0], self.odom[1] - self.prev_odom[1]
            c, s = math.cos(self.heading_offset), math.sin(self.heading_offset)
            self.pos = (self.pos[0] + c * dx - s * dy, self.pos[1] + s * dx + c * dy)
        self.prev_odom = self.odom

    def _on_estop(self, msg):
        self.estop = msg.data

    # ── helpers ────────────────────────────────────────────────────────────
    def fix_ok(self):
        return bool(self.fixes) and time.monotonic() - self.fixes[-1][0] < self.fix_timeout

    def average_fix(self, seconds):
        now = time.monotonic()
        recent = [(x, y) for t, x, y in self.fixes if now - t <= seconds]
        if not recent:
            return None
        return (sum(p[0] for p in recent) / len(recent), sum(p[1] for p in recent) / len(recent))

    def heading(self):
        return wrap(self.odom[2] + self.heading_offset)

    def drive(self, v, w):
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = max(-self.turn_speed, min(self.turn_speed, w))
        self.cmd_pub.publish(cmd)

    def stop(self):
        self.cmd_pub.publish(Twist())

    def set_state(self, state):
        self.get_logger().info(f'→ {state}')
        self.state = state
        self.state_start = time.monotonic()

    def log(self, text, every=1.0):
        if time.monotonic() - self.last_log >= every:
            self.get_logger().info(text)
            self.last_log = time.monotonic()

    def update_heading_from_gps(self):
        """On straight stretches, compare GPS and odometry displacement directions."""
        gps = self.average_fix(1.0)
        if gps is None:
            return
        if self.snapshot is None:
            self.snapshot = (gps, self.odom[:2])
            return
        (gx0, gy0), (ox0, oy0) = self.snapshot
        gdx, gdy = gps[0] - gx0, gps[1] - gy0
        odx, ody = self.odom[0] - ox0, self.odom[1] - oy0
        if math.hypot(odx, ody) < self.heading_update_dist:
            return
        measured = wrap(math.atan2(gdy, gdx) - math.atan2(ody, odx))
        self.heading_offset = wrap(self.heading_offset + self.heading_gain * wrap(measured - self.heading_offset))
        self.snapshot = (gps, self.odom[:2])

    # ── state machine (10 Hz) ──────────────────────────────────────────────
    def _step(self):
        if self.state == 'DONE':
            return
        if self.odom is None:
            self.log('Waiting for /odom (is the motor driver running?)', 3.0)
            return

        # Safety pause
        if self.state not in ('WAIT_FIX',) and (self.estop or not self.fix_ok()):
            if self.state != 'PAUSE':
                self.paused_state = self.state
                self.get_logger().warn('PAUSE: ' + ('e-stop active' if self.estop else 'GPS fix lost'))
                self.set_state('PAUSE')
            self.stop()
            return
        if self.state == 'PAUSE':
            self.get_logger().info('Resuming')
            self.snapshot = None
            if self.paused_state == 'CALIBRATE':
                self.calib_start = None          # restart the calibration drive cleanly
                if hasattr(self, "calib_stop_time"):
                    del self.calib_stop_time
            if self.leg_deadline is not None:
                self.leg_deadline += time.monotonic() - self.state_start
            self.set_state(self.paused_state)
            return

        if self.state == 'WAIT_FIX':
            self.stop()
            if self.fix_ok() and time.monotonic() - self.fixes[0][0] > 3.0 and not self.estop:
                self.set_state('CALIBRATE')
            else:
                self.log('Waiting for a GPS fix (stand still)…', 3.0)
            return

        if self.state == 'CALIBRATE':
            if self.calib_start is None:
                self.stop()
                if time.monotonic() - self.state_start < 2.0:
                    return                                   # stand still, then average
                self.calib_start = (self.average_fix(2.0), self.odom[:2])
                self.get_logger().info(f'Calibration: driving {self.calib_distance:.1f} m straight ahead')
            (gx0, gy0), (ox0, oy0) = self.calib_start
            travelled = math.hypot(self.odom[0] - ox0, self.odom[1] - oy0)
            if travelled < self.calib_distance:
                self.drive(self.speed, 0.0)
                return
            self.stop()
            if not hasattr(self, 'calib_stop_time'):
                self.calib_stop_time = time.monotonic()
            if time.monotonic() - self.calib_stop_time < 2.0:
                return                                       # let it settle, then average
            gx1, gy1 = self.average_fix(2.0)
            gps_dist = math.hypot(gx1 - gx0, gy1 - gy0)
            gps_bearing = math.atan2(gy1 - gy0, gx1 - gx0)
            odom_bearing = math.atan2(self.odom[1] - oy0, self.odom[0] - ox0)
            self.heading_offset = wrap(gps_bearing - odom_bearing)
            self.pos = (gx1, gy1)
            self.get_logger().info(
                f'Calibrated: odometry {travelled:.2f} m, GPS {gps_dist:.2f} m, robot heading '
                f'{math.degrees(self.heading()):.0f}° (0° = east, 90° = north)')
            if gps_dist < 0.5 * self.calib_distance:
                self.get_logger().warn('GPS moved much less than the robot – heading may be poor')
            self.start_leg()
            return

        target = self.targets[self.index]
        dx, dy = target[0] - self.pos[0], target[1] - self.pos[1]
        dist = math.hypot(dx, dy)
        err = wrap(math.atan2(dy, dx) - self.heading())

        if dist < self.tolerance:
            self.stop()
            self.get_logger().info(f'Reached waypoint {self.index + 1}/{len(self.targets)} (±{dist:.2f} m)')
            self.index += 1
            if self.index >= len(self.targets):
                self.get_logger().info('All waypoints reached – done')
                self.set_state('DONE')
            else:
                self.start_leg()
            return
        if time.monotonic() > self.leg_deadline:
            self.stop()
            self.get_logger().error(f'Timeout on waypoint {self.index + 1} ({dist:.1f} m left) – stopping')
            self.set_state('DONE')
            return

        if self.state == 'TURN':
            if abs(err) < math.radians(10):
                self.snapshot = None
                self.set_state('DRIVE')
                return
            self.drive(self.turn_forward_speed, math.copysign(self.turn_speed, err))
        else:  # DRIVE
            if abs(err) > math.radians(45):
                self.set_state('TURN')
                return
            self.drive(self.speed, self.steer_gain * err)
            if abs(err) < math.radians(15):
                self.update_heading_from_gps()
            else:
                self.snapshot = None
        self.log(f'WP {self.index + 1}: {dist:.1f} m, heading error {math.degrees(err):+.0f}°')

    def start_leg(self):
        target = self.targets[self.index]
        dist = math.hypot(target[0] - self.pos[0], target[1] - self.pos[1])
        self.leg_deadline = time.monotonic() + dist / self.speed * 3.0 + 30.0
        self.get_logger().info(f'Heading for waypoint {self.index + 1}/{len(self.targets)}, {dist:.1f} m away')
        self.set_state('TURN')


def main(args=None):
    rclpy.init(args=args)
    node = WaypointFollower()
    try:
        while rclpy.ok() and node.state != 'DONE':
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            for _ in range(3):
                node.stop()
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
