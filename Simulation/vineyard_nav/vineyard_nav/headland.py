"""
Step 5c: the headland turn: from the end of one alley to the start of the next.

  1. map     the vine rows near the turn (from the vineyard file) + everything the LiDAR has
             seen in the last few seconds (posts, anchors, a person, a tractor)
  2. plan    A* from where the rover is to the next alley's entry point (grid_planner.py)
  3. drive   turn on the spot to face the path, then follow it with pure pursuit
  4. align   at the entry point, turn on the spot to face down the new alley. It lines up
             with the rows it SEES (row detector) rather than its own heading estimate: tracks
             skid when turning on the spot, so after a 180° turn the odometry heading can be
             10-20° off, while the rows ahead show the true direction to about a degree.
  5. done    the row follower takes over

While driving it re-plans every `replan_every` s with the newest LiDAR data, and at once if
something new blocks the path. It never drives into a LiDAR point straight in front of it
(safety bubble). If the bubble keeps it waiting for `unstick_after` s (e.g. it starts right
next to a post and every path leaves at that angle), it backs up `back_distance` m, or turns
on the spot if something is behind it too, and plans again from there. If there is no path at all it waits (state 'blocked') and keeps re-planning,
and gives up after `give_up_after` s (state 'failed').

Everything is in the vineyard's local metres, using the PoseEstimator's pose (GPS + odometry).
"""
import math
from collections import deque

from vineyard_nav.geo import wrap
from vineyard_nav.grid_planner import GridMap
from vineyard_nav.row_detect import RowDetector

DEFAULTS = {
    'speed': 0.25,           # m/s on the path
    'turn_rate': 0.5,        # rad/s when turning on the spot
    'lookahead': 0.6,        # m, pure pursuit on the path
    'pivot_angle': 40.0,     # deg: turn on the spot first when the path is this far off
    'goal_tolerance': 0.25,  # m
    'align_tolerance': 4.0,  # deg
    'margin': 3.0,           # m of map around start and goal
    'memory': 12.0,          # s of LiDAR scans in the map (a turn takes ~15 s; a narrow-view
                             # LiDAR like the Mid-70 must remember what is now beside it)
    'max_range': 6.0,        # m, LiDAR points further away are not mapped
    'replan_every': 1.0,     # s
    'bubble': 0.45,          # m ahead of the front: never drive into a point there
    'front': 0.5,
    'half_width': 0.35,
    'give_up_after': 60.0,   # s without a path
    'unstick_after': 2.0,    # s waiting at the safety bubble before backing up
    'back_distance': 0.4,    # m
    'hard_radius': 0.5,      # m, see grid_planner
    'soft_radius': 1.0,
    'alley_width': 2.2,      # for the row detector used when aligning
    'smooth_clearance': 0.6, # m: path smoothing keeps at least this far from everything
    'look_at_rows': True,    # at the goal: line up by the rows (vineyard); False = by odometry only
}


class HeadlandTurn:
    def __init__(self, rows, goal, goal_yaw, scans=None, **params):
        """rows: [(ax, ay, bx, by)] vine rows in vineyard metres; goal: (x, y) entry point of
        the next alley; goal_yaw: direction of that alley (rad); scans: LiDAR points already
        seen, [(t, [(x, y) in vineyard metres])], so the map starts with them."""
        unknown = set(params) - set(DEFAULTS)
        if unknown:
            raise TypeError(f'unknown headland parameters: {sorted(unknown)}')
        self.p = dict(DEFAULTS)
        self.p.update(params)
        self.rows = rows
        self.goal = goal
        self.goal_yaw = goal_yaw
        self.scans = deque(scans or [])   # (t, [(x, y) in vineyard metres])
        self.path = None
        self.map = None
        self.state = 'planning'
        self.last_plan = -1e9
        self.no_path_since = None
        self.waiting_since = None
        self.recovery = None         # {'mode': 'back'|'dodge', ...}
        self.target = None
        self.aligner = RowDetector(alley_width=self.p['alley_width'])
        self.align_source = None     # 'rows' or 'estimate'

    # ── map + plan ────────────────────────────────────────────────────────────
    def _build_map(self, start):
        p = self.p
        m = p['margin']
        gx, gy = self.goal
        g = GridMap(min(start[0], gx) - m, min(start[1], gy) - m, max(start[0], gx) + m,
                    max(start[1], gy) + m, hard_radius=p['hard_radius'], soft_radius=p['soft_radius'],
                    smooth_clearance=p['smooth_clearance'])
        for ax, ay, bx, by in self.rows:
            g.add_segment(ax, ay, bx, by)
        for _, pts in self.scans:
            for x, y in pts:
                g.add_point(x, y)
        return g

    def plan_now(self, pose, t):
        """Plan once without driving (e.g. to ask the operator first). Returns the path or None."""
        self._plan(pose, t)
        return self.path

    def _plan(self, pose, t):
        self.map = self._build_map(pose[:2])
        self.path = self.map.astar(pose[:2], self.goal)
        self.last_plan = t
        if self.path is None:
            if self.no_path_since is None:
                self.no_path_since = t
        else:
            self.no_path_since = None

    # ── one control step ──────────────────────────────────────────────────────
    def step(self, scan_points, t, pose):
        """scan_points: this scan in the rover frame; pose: (x, y, yaw) in vineyard metres.
        Returns (v, w)."""
        p = self.p
        if self.state in ('done', 'failed'):
            return 0.0, 0.0
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        near = [(px, py) for px, py in scan_points if math.hypot(px, py) <= p['max_range']
                and not (abs(px) <= p['front'] and abs(py) <= p['half_width'] + 0.05)]
        self.scans.append((t, [(x + c * px - s * py, y + s * px + c * py) for px, py in near]))
        while self.scans and t - self.scans[0][0] > p['memory']:
            self.scans.popleft()

        dist_goal = math.hypot(self.goal[0] - x, self.goal[1] - y)
        if self.state in ('align', 'look') or dist_goal < p['goal_tolerance']:
            return self._align(scan_points, yaw)

        if self.recovery is not None:
            out = self._recover(near, t, pose)
            if out is not None:
                return out

        if (self.path is None or t - self.last_plan >= p['replan_every']
                or (self.map is not None and self._new_obstacle_on_path(near, pose))):
            self._plan(pose, t)
        if self.path is None:
            if t - self.no_path_since > p['give_up_after']:
                self.state = 'failed'
            else:
                self.state = 'blocked'
            return 0.0, 0.0

        tx, ty = self._lookahead_point(x, y)
        self.target = (tx, ty)
        alpha = wrap(math.atan2(ty - y, tx - x) - yaw)
        if abs(alpha) > math.radians(p['pivot_angle']):
            self.state = 'pivoting'
            return 0.0, math.copysign(p['turn_rate'], alpha)
        self.state = 'driving'
        if any(p['front'] < px <= p['front'] + p['bubble'] and abs(py) <= p['half_width'] for px, py in near):
            self.state = 'waiting'                         # something right in front: re-plan
            self.last_plan = -1e9
            if self.waiting_since is None:
                self.waiting_since = t
            elif t - self.waiting_since > p['unstick_after']:
                self.recovery = {'mode': 'back', 'from': (x, y), 't': t}
                self.waiting_since = None
            return 0.0, 0.0
        self.waiting_since = None
        v = p['speed'] * max(0.3, math.cos(alpha)) * min(1.0, dist_goal / 0.6 + 0.3)
        Ld = max(0.2, math.hypot(tx - x, ty - y))
        w = 2.0 * v * math.sin(alpha) / Ld
        return v, max(-p['turn_rate'], min(p['turn_rate'], w))

    def _recover(self, near, t, pose):
        """Back up a little (or turn away if something is behind too). None when finished."""
        p, r = self.p, self.recovery
        x, y, yaw = pose
        if r['mode'] == 'back':
            self.state = 'backing'
            moved = math.hypot(x - r['from'][0], y - r['from'][1])
            rear = any(-p['front'] - 0.6 <= px < -p['front'] and abs(py) <= p['half_width'] for px, py in near)
            if moved < p['back_distance'] and not rear and t - r['t'] < 8.0:
                return -0.1, 0.0
            if rear and moved < 0.1:
                self.recovery = {'mode': 'dodge', 'to': wrap(yaw + math.radians(45))}
                return 0.0, 0.0
        elif r['mode'] == 'dodge':
            self.state = 'dodging'
            err = wrap(r['to'] - yaw)
            if abs(err) > math.radians(3):
                return 0.0, math.copysign(p['turn_rate'], err)
        self.recovery = None
        self.last_plan = -1e9                              # plan again from here
        return None

    def _align(self, scan_points, yaw):
        """Turn on the spot to face down the new alley ("stop and look"):
        1. turn until the ESTIMATED heading matches the alley (good to ~10-20° after a turn)
        2. stand still and look: a fresh row detector measures the true angle to the rows
        3. turn by exactly that angle, look again; done when the rows are within tolerance
        Measuring only while standing still keeps the row detector reliable."""
        p = self.p
        tol = math.radians(p['align_tolerance'])
        if self.state != 'align' and self.state != 'look':
            self.state, self.align_yaw, self.looks = 'align', self.goal_yaw, 0
        if self.state == 'align':
            err = wrap(self.align_yaw - yaw)
            if abs(err) >= tol:
                return 0.0, math.copysign(min(p['turn_rate'], max(0.15, abs(err))), err)
            if not p['look_at_rows']:
                self.state, self.align_source = 'done', 'estimate'
                return 0.0, 0.0
            self.state, self.look_scans = 'look', 0
            self.aligner.reset()
            return 0.0, 0.0
        # look: let the rover settle for a scan, then average a few stationary scans
        self.look_scans += 1
        if self.look_scans < 2:
            return 0.0, 0.0
        rows = self.aligner.update(scan_points)
        if self.look_scans < 4:
            return 0.0, 0.0
        self.looks += 1
        if rows.seen == 'both' and min(rows.ahead_left, rows.ahead_right) > 2.0:
            self.align_source = 'rows'
            if abs(rows.heading) < tol or self.looks > 4:
                self.state = 'done'
                return 0.0, 0.0
            self.align_yaw = wrap(yaw - rows.heading)      # turn by the measured angle
            self.state = 'align'
            return 0.0, 0.0
        self.align_source = 'estimate'                      # rows not visible: trust the estimate
        self.state = 'done'
        return 0.0, 0.0

    def _new_obstacle_on_path(self, near, pose):
        if self.path is None:
            return False
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        for px, py in near:
            wx, wy = x + c * px - s * py, y + s * px + c * py
            if self._dist_to_path(wx, wy) < self.p['hard_radius'] * 0.8:
                return True
        return False

    def _dist_to_path(self, x, y):
        best = float('inf')
        for (x0, y0), (x1, y1) in zip(self.path, self.path[1:]):
            dx, dy = x1 - x0, y1 - y0
            L2 = dx * dx + dy * dy
            u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / L2))
            best = min(best, math.hypot(x - (x0 + u * dx), y - (y0 + u * dy)))
        return best

    def _lookahead_point(self, x, y):
        """The point on the path `lookahead` m beyond the closest point to the rover."""
        L = self.p['lookahead']
        best, best_i, best_u = float('inf'), 0, 0.0
        for i, ((x0, y0), (x1, y1)) in enumerate(zip(self.path, self.path[1:])):
            dx, dy = x1 - x0, y1 - y0
            L2 = dx * dx + dy * dy
            u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / L2))
            d = math.hypot(x - (x0 + u * dx), y - (y0 + u * dy))
            if d < best:
                best, best_i, best_u = d, i, u
        remaining = L
        i, u = best_i, best_u
        while i < len(self.path) - 1:
            (x0, y0), (x1, y1) = self.path[i], self.path[i + 1]
            seg = math.hypot(x1 - x0, y1 - y0)
            left = seg * (1.0 - u)
            if left >= remaining and seg > 0:
                f = u + remaining / seg
                return x0 + f * (x1 - x0), y0 + f * (y1 - y0)
            remaining -= left
            i, u = i + 1, 0.0
        return self.path[-1]

    def status(self):
        return {'state': self.state, 'align_source': self.align_source, 'path': None if self.path is None else [[round(a, 2), round(b, 2)] for a, b in self.path]}
