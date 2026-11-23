"""
Indoor test mode: drive between two "rows" of anything (chairs, boxes, walls), with no vineyard,
no route and no GPS. Plain Python: the ROS node (corridor_node.py), the laptop simulator demo
(corridor_sim.py) and the tests all use it.

What the rover does (CorridorFollower):
  two sides   a line through the points on each side (shared-slope least squares, as in the
              vineyard), the line halfway between them is the path, pure pursuit follows it.
              The width is measured, not assumed (chairs are never exactly 2.2 m apart).
  one side    the other side ended or isn't there: keep following at the same distance from
              the side that is still seen (wall_distance from it if both were never seen)
  obstacle    on the path: slow down, stop. Still there after `detour_after` s: A* around it,
              in the odometry frame (no GPS indoors), back onto the middle line behind it.
              The A* stays between the two side lines and keeps the rover's CORNERS clear (half
              its diagonal + 5 cm from everything). No way through for `give_up_after` s, or
              the way round fails twice: stop
  end         both sides end (or the one side it follows): stop
  lost        nothing on either side for a moment: stop

Safety (CorridorRunner), between the follower and the motors, whatever the follower says:
  - drives only after start(), and stops for good (until start() again) on stop(), the e-stop,
    the end of the row, losing the rows, or any of the checks below
  - the web page must call heartbeat() at least every `heartbeat_timeout` s while driving
    (closed page, lost WiFi: it stops)
  - no LiDAR scan or no odometry for `sensor_timeout` s: stop
  - the e-stop signal must be arriving (the Robot Brain bridge running) before it starts
  - never drives backwards (a Mid-70 only looks ahead), speed capped at max_speed
  - anything within `bubble` m in front of the rover: no forward speed
  - no turning while anything remembered is beside the rover, closer than its corners swing

Near-field memory (NearMemory): a Mid-70 sits on one front corner and looks ahead in a 70° cone,
so things close to the other front corner, and everything beside the rover, drop out of view
before the rover reaches them. Everything seen within 2.5 m is therefore remembered (odometry
frame, up to 12 s), and only forgotten when the LiDAR sees THROUGH that spot (a return from
further away in the same direction). The obstacle stop, the front safety box and the turning
guard all use it.
"""
import math

from vineyard_nav.headland import HeadlandTurn
from vineyard_nav.obstacle import ObstacleCheck
from vineyard_nav.row_detect import RowDetector
from vineyard_nav.row_follow import RowFollower

# The rover and how slowly it drives indoors. Measure the real rover and the LiDAR position!
DEFAULTS = {
    'rover_length': 1.0,      # m (front to back)
    'rover_width': 0.7,       # m (outside of the tracks / frame)
    'speed': 0.15,            # m/s along the corridor (the web page can change it)
    'max_speed': 0.2,         # m/s: never faster, whatever is asked
    'max_turn': 0.4,          # rad/s while driving forward
    'spin_turn': 0.7,         # rad/s at least when turning on the spot: the tracks have to break
                              # loose sideways, which a slow turn doesn't manage (page slider)
    'max_spin_turn': 1.0,     # rad/s: the motor driver allows ~1.08 on the spot
    'wall_distance': 0.8,     # m from the only side, until a width has been measured
    'detour_after': 3.0,      # s blocked before planning around the obstacle
    'detour_speed': 0.1,      # m/s on the A* path
    'give_up_after': 30.0,    # s blocked with no way round: stop
    'bubble': 0.35,           # m ahead of the front: never drive forward into anything there
    'heartbeat_timeout': 1.0,  # s without the web page: stop
    'sensor_timeout': 0.5,    # s without a scan or odometry: stop
    'estop_timeout': 1.0,     # s without the e-stop signal: refuse to start / stop
    'laser_x': 0.3,           # m: the LiDAR ahead of the rover centre ...
    'laser_y': 0.0,           # m: ... and to its left (right = negative)
}


class NearMemory:
    """Points seen close to the rover, kept in the odometry frame until the LiDAR sees through
    them or `keep` s pass (see the module docstring)."""

    BIN = 0.02                    # rad: direction bins for the see-through test

    def __init__(self, laser=(0.3, 0.0), reach=2.5, keep=12.0):
        self.laser, self.reach, self.keep = laser, reach, keep
        self.clear()

    def clear(self):
        self.pts = []             # [t, x, y] in the odometry frame
        self.last_store = None    # (t, x, y) of the rover when points were last stored

    def update(self, points, t, pose):
        x0, y0, a0 = pose
        c, s = math.cos(a0), math.sin(a0)
        lx, ly = self.laser
        # nearest return per direction, seen from the LiDAR
        nearest = {}
        for x, y in points:
            k = int(math.atan2(y - ly, x - lx) // self.BIN)
            d = math.hypot(x - lx, y - ly)
            if d < nearest.get(k, float('inf')):
                nearest[k] = d
        kept = []
        for p in self.pts:
            if t - p[0] > self.keep:
                continue
            dx, dy = p[1] - x0, p[2] - y0
            rx, ry = c * dx + s * dy, -s * dx + c * dy           # rover frame
            if math.hypot(rx, ry) > self.reach + 1.0:
                continue
            d = math.hypot(rx - lx, ry - ly)
            k = int(math.atan2(ry - ly, rx - lx) // self.BIN)
            seen = min(nearest.get(k, float('inf')), nearest.get(k - 1, float('inf')),
                       nearest.get(k + 1, float('inf')))
            if seen != float('inf') and seen > d + 0.3:
                continue                                         # seen through: it's gone
            kept.append(p)
        self.pts = kept
        last = self.last_store
        if last is None or t - last[0] >= 0.5 or math.hypot(x0 - last[1], y0 - last[2]) >= 0.05:
            self.pts += [[t, x0 + c * x - s * y, y0 + s * x + c * y] for x, y in points
                         if math.hypot(x, y) <= self.reach]
            self.last_store = (t, x0, y0)

    def rover_points(self, pose):
        x0, y0, a0 = pose
        c, s = math.cos(a0), math.sin(a0)
        return [(c * (p[1] - x0) + s * (p[2] - y0), -s * (p[1] - x0) + c * (p[2] - y0)) for p in self.pts]


class _ObstacleCheckWithMemory(ObstacleCheck):
    """The vineyard obstacle check, also fed with the near-field memory."""
    extra = ()

    def update(self, points, t, m=0.0, centre=0.0):
        return super().update(list(points) + list(self.extra), t, m, centre)


class CorridorFollower:
    """Two lines, one side, A* around obstacles. step() -> (v, w)."""

    def __init__(self, **params):
        unknown = set(params) - set(DEFAULTS)
        if unknown:
            raise TypeError(f'unknown corridor parameters: {sorted(unknown)}')
        self.p = dict(DEFAULTS)
        self.p.update(params)
        p = self.p
        hw, front = p['rover_width'] / 2, p['rover_length'] / 2
        self.detector = RowDetector(
            adapt_width=True, alley_width=2 * p['wall_distance'], body_x=front + 0.1,
            body_y=hw + 0.05, x_max=5.0, x_max_acquire=6.0, min_width=p['rover_width'] + 0.6,
            max_width=4.0, gate=0.35, end_gap=1.5, min_row_length=0.8)
        self.obstacles = _ObstacleCheckWithMemory(half_width=hw + 0.1, front=front, stop_distance=0.5,
                                                  slow_distance=1.5, clear_time=2.0)
        self.near = NearMemory((p['laser_x'], p['laser_y']))
        self.follower = RowFollower(self.detector, self.obstacles, speed=p['speed'],
                                    max_w=p['max_turn'], lookahead=1.2, search_speed=0.0,
                                    lost_timeout=2.0, acquire_timeout=5.0, memory=2.0,
                                    memory_distance=2.5, give_up_after=float('inf'),
                                    one_side_factor=0.7, thin=0.05)
        self.reset()

    def reset(self):
        self.follower.reset()
        self.near.clear()
        self.obstacles.extra = ()
        self.detector.p['alley_width'] = 2 * self.p['wall_distance']
        self.phase = 'follow'      # follow | detour | end | lost
        self.turn = None           # HeadlandTurn while going around an obstacle
        self.next_plan = 0.0       # no A* before this time (after a failed plan)
        self.detour_failures = 0
        self.no_way_since = None
        self.note = ''             # what it is doing, in words
        self.pose = None
        self.near_points = []

    def set_speed(self, v):
        self.p['speed'] = v
        self.follower.p['speed'] = v

    @property
    def mode(self):
        if self.phase != 'follow':
            return self.phase
        st = self.follower.state
        if st == 'following':
            return 'two sides'
        if st == 'one_side':
            return f'one side ({self.follower.estimate.seen})'
        return st

    def step(self, points, t, pose):
        """points: this scan in the rover frame (x ahead, y left); pose: odometry (x, y, yaw)."""
        self.pose = pose
        self.near.update(points, t, pose)
        self.near_points = self.near.rover_points(pose)
        self.obstacles.extra = self.near_points
        if self.phase in ('end', 'lost', 'stuck'):
            return 0.0, 0.0
        if self.phase == 'detour':
            return self._detour(points, t, pose)
        f = self.follower
        v, w = f.step(points, t, pose)
        if f.state == 'row_end':
            self.phase, self.note = 'end', 'end of the row: stopped'
            return 0.0, 0.0
        if f.state == 'lost':
            self.phase, self.note = 'lost', 'nothing on either side: stopped'
            return 0.0, 0.0
        if f.state == 'blocked':
            waited = self.obstacles.blocked_for(t)
            if self.no_way_since is not None and t - self.no_way_since > self.p['give_up_after']:
                self.phase, self.note = 'stuck', 'blocked and no way round: stopped'
                return 0.0, 0.0
            if self.no_way_since is None:
                self.note = f'obstacle ahead, waiting ({waited:.0f} s)'
            if waited >= self.p['detour_after'] and t >= self.next_plan:
                return self._plan_detour(t, pose)
            return 0.0, 0.0
        self.note, self.no_way_since = '', None
        return v, w

    @property
    def corner_radius(self):
        """How far the rover's corners are from its centre (what sweeps round when it turns)."""
        return math.hypot(self.p['rover_length'] / 2, self.p['rover_width'] / 2)

    # ── A* around an obstacle ────────────────────────────────────────────────
    def _plan_detour(self, t, pose):
        p, est, ob = self.p, self.follower.estimate, self.obstacles
        if est is None or est.seen == 'none':
            self.next_plan = t + 3.0
            return 0.0, 0.0
        dist = ob.distance if ob.distance is not None else ob.p['stop_distance']
        front = p['rover_length'] / 2
        gx = front + dist + 0.6 + max(1.0, p['rover_length'])  # past the obstacle (0.6 m deep)
        gy = est.m * gx + est.centre                           # on the middle line
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        goal = (x + c * gx - s * gy, y + s * gx + c * gy)
        goal_yaw = yaw + math.atan(est.m)
        hw, rc = p['rover_width'] / 2, self.corner_radius + 0.05

        def world(px, py):
            return x + c * px - s * py, y + s * px + c * py
        # stay inside the corridor: its two side lines are walls for the A*
        sides = []
        for cside in (est.c_left, est.c_right):
            a, b = world(-1.0, est.m * -1.0 + cside), world(gx + 1.0, est.m * (gx + 1.0) + cside)
            sides.append((a[0], a[1], b[0], b[1]))
        scans = [(th, pts) for th, _, pts in self.follower.history]
        turn = HeadlandTurn(sides, goal, goal_yaw, scans=scans, speed=p['detour_speed'],
                            turn_rate=p['spin_turn'], align_tolerance=6.0,
                            hard_radius=rc, soft_radius=rc + 0.3,
                            smooth_clearance=rc + 0.03, half_width=hw, front=front, bubble=0.3,
                            margin=1.5, memory=12.0, unstick_after=float('inf'),
                            give_up_after=15.0, look_at_rows=False, lookahead=0.5)
        turn.plan_now(pose, t)
        if turn.path is None:
            if self.no_way_since is None:
                self.no_way_since = t
            self.note = (f'obstacle ahead, no way round between the sides: waiting '
                         f'({t - self.no_way_since:.0f} s)')
            self.next_plan = t + 3.0
            return 0.0, 0.0
        self.turn, self.phase = turn, 'detour'
        self.detour_width = self.detector.p['alley_width']
        self.note = 'going around the obstacle (A*)'
        return 0.0, 0.0

    def _detour(self, points, t, pose):
        self.follower._remember(points, t, pose)    # keep the row memory current while going round
        v, w = self.turn.step(points, t, pose)
        if self.turn.state == 'done':
            self._back_to_following(pose, 'past the obstacle, following again')
            return 0.0, 0.0
        if self.turn.state == 'failed':
            self.detour_failures += 1
            if self.detour_failures >= 2:
                self.phase, self.turn = 'stuck', None
                self.note = 'could not get round the obstacle twice: stopped'
                return 0.0, 0.0
            self._back_to_following(pose, 'the way round did not work out')
            self.next_plan = t + 10.0                   # don't try again straight away
            return 0.0, 0.0
        return v, w

    def _back_to_following(self, pose, note):
        goal_yaw = self.turn.goal_yaw
        # keep the remembered points (odometry frame, still valid): a Mid-70 can't see the
        # rows beside the rover, only what it saw while going round
        f = self.follower
        f.obstacles.reset()
        f.state, f.last_seen, f.acquired, f.estimate, f.target = 'following', None, True, None, None
        self.detector.p['alley_width'] = self.detour_width
        heading = math.atan2(math.sin(pose[2] - goal_yaw), math.cos(pose[2] - goal_yaw))
        self.detector.seed(heading, 0.0)            # on the middle line, facing along it
        self.phase, self.turn, self.note = 'follow', None, note

    # ── for the web page ─────────────────────────────────────────────────────
    def view(self, max_points=1500):
        """What the rover sees and plans, in the rover frame (x ahead, y left)."""
        out = {'mode': self.mode, 'note': self.note, 'width': round(self.detector.p['alley_width'], 2)}
        if self.pose is None:
            return out
        x0, y0, a0 = self.pose
        c, s = math.cos(a0), math.sin(a0)

        def to_rover(gx, gy):
            dx, dy = gx - x0, gy - y0
            return [round(c * dx + s * dy, 2), round(-s * dx + c * dy, 2)]
        pts = [pt for _, _, scan in self.follower.history for pt in scan]
        step = max(1, len(pts) // max_points)
        out['points'] = [to_rover(*pt) for pt in pts[::step]]
        e = self.follower.estimate
        if self.phase == 'follow' and e is not None and e.seen != 'none':
            out['lines'] = {'m': round(e.m, 4), 'left': round(e.c_left, 3), 'right': round(e.c_right, 3),
                            'seen': e.seen}
            if self.follower.target:
                out['target'] = [round(v, 2) for v in self.follower.target]
        if self.turn is not None and self.turn.path:
            out['path'] = [to_rover(*pt) for pt in self.turn.path]
            out['goal'] = to_rover(*self.turn.goal)
        d = self.obstacles.distance
        if d is not None:
            out['obstacle'] = round(d, 2)
        return out


class CorridorRunner:
    """Start / stop and the safety checks around CorridorFollower (see the module docstring)."""

    def __init__(self, require_heartbeat=True, require_estop_signal=True, **params):
        self.follower = CorridorFollower(**params)
        self.p = self.follower.p
        self.require_heartbeat = require_heartbeat
        self.require_estop_signal = require_estop_signal
        self.state = 'stopped'
        self.reason = 'press Start'
        self.t = 0.0
        self.odom = None
        self.t_odom = self.t_scan = self.t_heartbeat = self.t_estop = None
        self.estop = False
        self.too_close = False
        self.turn_blocked = False
        self.last_points = []        # this scan, rover frame (shown on the page even when stopped)
        self.cmd = (0.0, 0.0)

    # ── operator ──────────────────────────────────────────────────────────────
    def start(self, t):
        problem = self._problem(t, starting=True)
        if problem:
            self.reason = f'cannot start: {problem}'
            return False, self.reason
        self.follower.reset()
        self.state, self.reason = 'running', ''
        return True, 'started'

    def stop(self, reason='STOP pressed'):
        self.reason = reason
        self.state = 'stopped'
        self.cmd = (0.0, 0.0)
        return True, 'stopped'

    def heartbeat(self, t):
        self.t_heartbeat = t

    def set_spin(self, w):
        """Turn speed on the spot (rad/s), from the page slider."""
        w = max(0.3, min(self.p['max_spin_turn'], float(w)))
        self.p['spin_turn'] = w
        if self.follower.turn is not None:
            self.follower.turn.p['turn_rate'] = w
        return w

    def set_speed(self, v):
        v = max(0.05, min(self.p['max_speed'], float(v)))
        self.follower.set_speed(v)
        return v

    # ── sensors ───────────────────────────────────────────────────────────────
    def on_odom(self, x, y, yaw, t):
        self.odom, self.t_odom, self.t = (x, y, yaw), t, t

    def on_estop(self, pressed, t):
        self.t_estop, self.t = t, t
        if pressed and not self.estop:
            self.stop('e-stop pressed')
        self.estop = bool(pressed)

    def on_scan(self, points, t):
        """Returns the (v, w) to send to the motors for this scan."""
        self.t_scan, self.t = t, t
        self.last_points = points
        if self.state != 'running':
            return 0.0, 0.0
        problem = self._problem(t)
        if problem:
            self.stop(problem)
            return 0.0, 0.0
        v, w = self.follower.step(points, t, self.odom)
        if self.follower.phase in ('end', 'lost', 'stuck'):
            self.stop(self.follower.note)
            return 0.0, 0.0
        # the safety gate: whatever the follower asked for
        v = max(0.0, min(v, self.p['max_speed']))
        if v < 0.05 and abs(w) > 0.05:
            # on the spot: at least spin_turn, so the tracks break loose instead of stalling
            w = math.copysign(min(max(abs(w), self.p['spin_turn']), self.p['max_spin_turn']), w)
        else:
            w = max(-self.p['max_turn'], min(self.p['max_turn'], w))
        near = list(points) + self.follower.near_points
        self.too_close = self._something_in_front(near)
        if self.too_close and v > 0.0:
            v = 0.0
        self.turn_blocked = abs(w) > 0.05 and self._something_beside(near)
        if self.turn_blocked:
            w = 0.0
        self.cmd = (v, w)
        return v, w

    def check(self, t):
        """Call often (e.g. 20 Hz). True if it just stopped: send a zero command now."""
        self.t = t
        if self.state == 'running':
            problem = self._problem(t)
            if problem:
                self.stop(problem)
                return True
        return False

    def _problem(self, t, starting=False):
        p = self.p
        if self.estop:
            return 'e-stop is pressed'
        if self.require_estop_signal and (self.t_estop is None or t - self.t_estop > p['estop_timeout']):
            return 'no e-stop signal (is the Robot Brain bridge running?)'
        if self.require_heartbeat and (self.t_heartbeat is None or t - self.t_heartbeat > p['heartbeat_timeout']):
            return 'web page not connected'
        if self.t_scan is None or t - self.t_scan > p['sensor_timeout']:
            return 'no LiDAR scan'
        if self.t_odom is None or t - self.t_odom > p['sensor_timeout']:
            return 'no odometry'
        return None

    def _something_in_front(self, near):
        """Anything (seen now or remembered) in a box `bubble` m deep in front of the rover, as
        wide as the rover + 5 cm each side."""
        front, hw = self.p['rover_length'] / 2, self.p['rover_width'] / 2 + 0.05
        return any(front < x <= front + self.p['bubble'] and abs(y) <= hw for x, y in near)

    def _something_beside(self, near):
        """Anything beside the rover (not ahead of its front) closer to its centre than its
        corners: turning would swing a corner into it."""
        r = self.follower.corner_radius + 0.05
        front = self.p['rover_length'] / 2
        return any(x <= front + 0.05 and math.hypot(x, y) < r for x, y in near)

    # ── reporting ─────────────────────────────────────────────────────────────
    def status(self, with_view=True):
        t = self.t

        def age(ts):
            return None if ts is None else round(t - ts, 2)
        d = {'state': self.state, 'reason': self.reason, 'speed': round(self.p['speed'], 2),
             'spin_turn': round(self.p['spin_turn'], 2), 'max_spin_turn': self.p['max_spin_turn'],
             'max_speed': self.p['max_speed'], 'cmd': [round(self.cmd[0], 3), round(self.cmd[1], 3)],
             'estop': self.estop, 'too_close': self.too_close, 'turn_blocked': self.turn_blocked,
             'ages': {'scan': age(self.t_scan), 'odom': age(self.t_odom), 'estop': age(self.t_estop),
                      'page': age(self.t_heartbeat)},
             'rover': {'length': self.p['rover_length'], 'width': self.p['rover_width'],
                       'bubble': self.p['bubble']}}
        if with_view:
            d['view'] = self.follower.view() if self.state == 'running' else {}
            step = max(1, len(self.last_points) // 600)
            d['scan'] = [[round(x, 2), round(y, 2)] for x, y in self.last_points[::step]]
        return d
