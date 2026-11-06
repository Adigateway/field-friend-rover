#!/usr/bin/env python3
"""
Record a vineyard (each vine row's two GPS end points) by driving the rover to them.

  ros2 run vineyard_nav row_recorder --ros-args -p file:=home -p end_offset:=1.5

For every row: park the rover IN LINE WITH THE ROW, just outside the end post (and beyond the
guy-wire anchor), stand still a few seconds, then

  ros2 service call /rows/save std_srvs/srv/Trigger     (1st call: end A of the row, 2nd: end B)
  ros2 service call /rows/undo std_srvs/srv/Trigger     (take back the last saved end)

and on to the next row. Rows can be done in any order and from either end.

`end_offset` is how far beyond the end posts you park (m); both ends are moved inwards by that
much. Sideways accuracy matters most: park exactly in line with the row. A metre of error
along the row only shifts where the rover starts turning.

The file (/root/aditya_ws/vineyards/<file>.json) is written after every complete row, in the
format the route planner and the simulator read.
"""
import os
import time
from collections import deque

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_srvs.srv import Trigger

from vineyard_nav import vineyard_file
from vineyard_nav.geo import to_local


class RowRecorder(Node):
    def __init__(self):
        super().__init__('row_recorder')
        self.name = self.declare_parameter('file', 'vineyard').value
        self.end_offset = float(self.declare_parameter('end_offset', 0.0).value)
        self.average_seconds = float(self.declare_parameter('average_seconds', 3.0).value)
        self.path = vineyard_file.vineyard_path(self.name)
        self.fixes = deque()            # (time, lat, lon, status)
        self.ends = []                  # [((latA, lonA), (latB, lonB))]
        self.pending = None             # end A of the row being recorded
        self.create_subscription(NavSatFix, '/fix', self._on_fix, 10)
        self.create_service(Trigger, '/rows/save', self._save)
        self.create_service(Trigger, '/rows/undo', self._undo)
        self.get_logger().info(f'Recording rows into {self.path} (end_offset {self.end_offset} m). '
                               'Save an end with: ros2 service call /rows/save std_srvs/srv/Trigger')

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
            response.message = 'No recent GPS fix: wait for a fix and stand still a few seconds'
            return response
        lat = sum(f[1] for f in recent) / len(recent)
        lon = sum(f[2] for f in recent) / len(recent)
        spread = max(abs(d) for f in recent for d in to_local(f[1], f[2], lat, lon))
        rtk = all(f[3] >= NavSatStatus.STATUS_GBAS_FIX for f in recent)
        note = f'{len(recent)} fixes, spread ±{spread:.2f} m' + ('' if rtk else ', NO RTK: metre-level error!')
        row = len(self.ends) + 1
        if self.pending is None:
            self.pending = (lat, lon)
            text = f'Row {row} end A saved ({note}). Now drive to the other end of row {row}.'
        else:
            a = self.pending
            length = to_local(lat, lon, a[0], a[1])
            length = (length[0] ** 2 + length[1] ** 2) ** 0.5
            try:
                spec = vineyard_file.build_spec(self.name, self.ends + [(a, (lat, lon))], self.end_offset)
            except ValueError as e:
                response.success = False
                response.message = f'Not saved: {e}'
                return response
            self.ends.append((a, (lat, lon)))
            self.pending = None
            vineyard_file.save(self.path, spec)
            text = f'Row {row} end B saved ({note}), row {length:.1f} m long. {row} rows → {self.path}'
        self.get_logger().info(text)
        response.success = True
        response.message = text
        return response

    def _undo(self, request, response):
        if self.pending is not None:
            self.pending = None
            text = f'End A of row {len(self.ends) + 1} removed'
        elif self.ends:
            self.pending = self.ends.pop()[0]
            if self.ends:
                vineyard_file.save(self.path, vineyard_file.build_spec(self.name, self.ends, self.end_offset))
            elif os.path.exists(self.path):
                os.remove(self.path)        # the only row was taken back
            text = f'End B of row {len(self.ends) + 1} removed (end A kept)'
        else:
            text = 'Nothing to undo'
        self.get_logger().info(text)
        response.success = True
        response.message = text
        return response


def main(args=None):
    rclpy.init(args=args)
    node = RowRecorder()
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
