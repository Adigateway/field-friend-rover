#!/usr/bin/env python3
"""
Record GPS waypoints while driving the robot by hand.

  ros2 run gps_waypoints waypoint_recorder --ros-args -p file:=square

Drive to a corner, stand still for a few seconds, then in another terminal:

  ros2 service call /waypoints/save std_srvs/srv/Trigger     (store the current position)
  ros2 service call /waypoints/undo std_srvs/srv/Trigger     (remove the last waypoint)

Each waypoint is the average of the GPS fixes from the last `average_seconds` seconds.
The file is written after every save: /root/aditya_ws/waypoints/<file>.json
"""
import time
from collections import deque

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_srvs.srv import Trigger

from gps_waypoints.geo import save_waypoints, to_local


class WaypointRecorder(Node):
    def __init__(self):
        super().__init__('waypoint_recorder')
        self.file = self.declare_parameter('file', 'waypoints').value
        self.average_seconds = float(self.declare_parameter('average_seconds', 3.0).value)
        self.fixes = deque()          # (time, lat, lon, status)
        self.waypoints = []
        self.create_subscription(NavSatFix, '/fix', self._on_fix, 10)
        self.create_service(Trigger, '/waypoints/save', self._save)
        self.create_service(Trigger, '/waypoints/undo', self._undo)
        self.get_logger().info(f'Recording waypoints into "{self.file}". '
                               'Save with: ros2 service call /waypoints/save std_srvs/srv/Trigger')

    def _on_fix(self, msg):
        if msg.status.status < NavSatStatus.STATUS_FIX:
            return
        now = time.monotonic()
        self.fixes.append((now, msg.latitude, msg.longitude, msg.status.status))
        while self.fixes and now - self.fixes[0][0] > self.average_seconds:
            self.fixes.popleft()

    def _save(self, request, response):
        recent = [f for f in self.fixes if time.monotonic() - f[0] <= self.average_seconds]
        if len(recent) < 2:
            response.success = False
            response.message = 'No recent GPS fix – wait for a fix and stand still a few seconds'
            return response
        lat = sum(f[1] for f in recent) / len(recent)
        lon = sum(f[2] for f in recent) / len(recent)
        # spread of the averaged fixes, as a rough quality hint
        spread = max(abs(d) for f in recent for d in to_local(f[1], f[2], lat, lon))
        self.waypoints.append({'lat': lat, 'lon': lon, 'samples': len(recent)})
        path = save_waypoints(self.file, self.waypoints)

        text = f'Waypoint {len(self.waypoints)} saved ({len(recent)} fixes, spread ±{spread:.2f} m)'
        if len(self.waypoints) > 1:
            first = self.waypoints[0]
            x, y = to_local(lat, lon, first['lat'], first['lon'])
            text += f' – {x:+.1f} m east, {y:+.1f} m north of waypoint 1'
        self.get_logger().info(text + f' → {path}')
        response.success = True
        response.message = text
        return response

    def _undo(self, request, response):
        if self.waypoints:
            self.waypoints.pop()
            save_waypoints(self.file, self.waypoints)
        response.success = True
        response.message = f'{len(self.waypoints)} waypoints left'
        self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = WaypointRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
