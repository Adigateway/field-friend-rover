"""
Step 3b: drive along the alley centre found by the RowDetector (pure pursuit).

Pure pursuit: pick the point on the alley centre line `lookahead` metres ahead of the rover
and drive the circular arc that passes through it. Short lookahead = sharp, twitchy steering;
long lookahead = smooth but slow to correct. No ROS in here: the ROS node, the simulator demo
and the tests all call RowFollower.step().

Point memory: with sparse rows (missing vines, no leaves) a single scan may hold only a few
trunks. When an odometry pose is given, scans are kept for `memory` seconds, or until the rover
has driven `memory_distance` m past them, whichever is longer, and moved along with the rover.
So every trunk seen once keeps counting while it is nearby. This matters most for a LiDAR that
only looks ahead (Livox Mid-70: 70° cone): it never sees the vines beside the rover, so it
has to remember them to know where the row ends. Odometry drift over a few metres is
millimetres to a centimetre or two, so this is safe.

States (RowFollower.state):
  following   both rows seen, driving at full speed
  one_side    only one row seen (gap, missing vines): slower, other row assumed alley_width away
  searching   no row seen for a moment: keep creeping along the last known line
  lost        no row for `lost_timeout` s (or none found within `acquire_timeout` s): stop
  row_end     both rows have ended: stop (the mission manager takes over from here)
  blocked     something in the rover's path (step 4, obstacle.py): stopped, waiting for it to clear
  stuck       blocked for longer than `give_up_after` s: stop for good (a person must help)

Near an obstacle it slows down first (slow zone), then stops (stop zone).
"""
import math
from collections import deque

from vineyard_nav.obstacle import ObstacleCheck
from vineyard_nav.row_detect import RowDetector

DEFAULTS = {
    'speed': 0.3,            # m/s along the alley
    'max_w': 0.6,            # rad/s
    'lookahead': 1.5,        # m
    'one_side_factor': 0.6,  # speed factor with only one row seen
    'search_speed': 0.1,     # m/s while briefly seeing nothing
    'lost_timeout': 1.5,     # s without rows once they were seen -> lost
    'acquire_timeout': 5.0,  # s to find the rows at all when starting
    'stop_at_end': True,
    'memory': 2.0,           # s of scans to keep at least (needs the odometry pose); 0 = off
    'memory_distance': 2.5,  # m: ... and until the rover has driven this far past them
    'memory_max': 20.0,      # s: never longer than this (standing still)
    'thin': None,            # m: keep one remembered point per square this big (speed on a
                             # Jetson Nano: the same trunk is hit again in every scan)
    'give_up_after': 60.0,   # s blocked by an obstacle before giving up (state 'stuck')
}


class RowFollower:
    def __init__(self, detector=None, obstacles=None, **params):
        unknown = set(params) - set(DEFAULTS)
        if unknown:
            raise TypeError(f'unknown row follower parameters: {sorted(unknown)}')
        self.p = dict(DEFAULTS)
        self.p.update(params)
        self.detector = detector or RowDetector()
        self.obstacles = obstacles or ObstacleCheck()
        self.reset()

    def reset(self):
        self.detector.reset()
        self.obstacles.reset()
        self.t = 0.0
        self.speed_factor = 1.0
        self.state = 'following'
        self.last_seen = None
        self.acquired = False       # rows seen at least once since reset
        self.estimate = None
        self.target = None          # (x, y) pursuit point in the rover frame
        self.history = deque()      # (t, odometer m, points in the odom frame)
        self.odometer = 0.0         # m driven since reset
        self._last_pose = None

    def _remember(self, points, t, pose):
        """Add this scan to the memory and return all remembered points in the rover frame.
        A scan is stored only after the rover moved 5 cm or 0.5 s passed: standing still, new
        scans add nothing (but the current scan is always used)."""
        p = self.p
        x0, y0, a0 = pose
        if self._last_pose is not None:
            self.odometer += math.hypot(x0 - self._last_pose[0], y0 - self._last_pose[1])
        self._last_pose = pose
        c, s = math.cos(a0), math.sin(a0)
        current = [(x0 + c * x - s * y, y0 + s * x + c * y) for x, y in points]
        last = self.history[-1] if self.history else None
        stored = last is None or self.odometer - last[1] >= 0.05 or t - last[0] >= 0.5
        if stored:
            self.history.append((t, self.odometer, current))
        while self.history:
            t0, d0, _ = self.history[0]
            age, driven = t - t0, self.odometer - d0
            if age > p['memory_max'] or (age > p['memory'] and driven > p['memory_distance']):
                self.history.popleft()
            else:
                break
        out = []
        for pts in [h[2] for h in self.history] + ([] if stored else [current]):
            for gx, gy in pts:
                dx, dy = gx - x0, gy - y0
                out.append((c * dx + s * dy, -s * dx + c * dy))
        return out

    def step(self, points, t, pose=None):
        """One scan (points in the rover frame, time in s, odometry pose (x, y, yaw) or None)
        -> (v, w) command."""
        p = self.p
        self.t = t
        if self.state == 'stuck':
            return 0.0, 0.0
        scan = points                               # this scan only, for the obstacle check
        if pose is not None and p['memory'] > 0:
            points = self._remember(points, t, pose)
            if p['thin']:
                g, cells = p['thin'], {}
                for pt in points:
                    cells.setdefault((int(pt[0] // g), int(pt[1] // g)), pt)
                points = list(cells.values())
        est = self.detector.update(points)
        self.estimate = est
        if self.last_seen is None:
            self.last_seen = t
        if est.seen != 'none':
            self.last_seen = t
            self.acquired = True

        if p['stop_at_end'] and est.seen != 'none' and self.detector.row_ended(est):
            self.state = 'row_end'
            return 0.0, 0.0
        if est.seen == 'none':
            if t - self.last_seen > (p['lost_timeout'] if self.acquired else p['acquire_timeout']):
                self.state = 'lost'
                return 0.0, 0.0
            self.state, v = 'searching', p['search_speed']
        elif est.seen == 'both':
            self.state, v = 'following', p['speed']
        else:
            self.state, v = 'one_side', p['speed'] * p['one_side_factor']

        # obstacles in the rover's path (step 4)
        self.speed_factor = self.obstacles.update(scan, t, est.m, est.centre)
        if self.speed_factor == 0.0:
            if self.obstacles.blocked_for(t) > p['give_up_after']:
                self.state = 'stuck'
            else:
                self.state = 'blocked'
            return 0.0, 0.0

        L = p['lookahead']
        yt = est.m * L + est.centre               # centre line at x = L
        self.target = (L, yt)
        curvature = 2.0 * yt / (L * L + yt * yt)
        # slow down when badly off line, so the correction does not overshoot into a row
        v *= max(0.4, math.cos(est.heading) - min(0.5, abs(est.offset)))
        v *= self.speed_factor
        w = max(-p['max_w'], min(p['max_w'], v * curvature))
        return v, w

    def status(self):
        d = {'state': self.state, 'speed_factor': round(self.speed_factor, 2)}
        if self.estimate is not None:
            d.update(self.estimate.as_dict())
        o = self.obstacles
        if o.distance is not None:
            d['obstacle_distance'] = round(o.distance, 2)
        if o.blocked:
            d['blocked_for'] = round(o.blocked_for(self.t), 1)
        return d
