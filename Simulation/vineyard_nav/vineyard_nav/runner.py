"""
Step 6: the mission as the operator sees it: start / pause / resume / stop, e-stop, and
safety checks on the sensors. Plain Python: the ROS node (mission_node.py) and the simulator
tools both use it, so what is tested in the simulator is exactly what runs on the rover.

States:
  idle         nothing to do
  waiting_gps  started, waiting for the first GPS fix (the route starts at the nearest corner)
  running      the Mission is driving (its phase says what it's doing)
  paused       by the operator or the e-stop; resume() continues where it was
  done         every alley driven
  failed       the Mission couldn't go on (reason in status); resume() retries that step
  stopped      stop() was called; start() begins a new mission

Blocked in an alley: status()['question'] asks the operator; answer('detour' | 'skip' | 'wait').

Safety: while running, if no LiDAR scan or no odometry arrived for `sensor_timeout` s, the
command is zero (and status says why) until they're back. If it has been driving for
`stall_time` s but the odometry hasn't moved (encoder fault, or the tracks are stuck), it
pauses and needs resume(). No GPS for `gps_timeout` s is only a warning: in the alleys it
steers by the rows, and the turns run on odometry. The e-stop always pauses, and driving
only goes on after an explicit resume().
"""
import math

from vineyard_nav.geo import to_local
from vineyard_nav.localization import PoseEstimator
from vineyard_nav.mission import Mission
from vineyard_nav.route import alley_position, plan_route


class MissionRunner:
    def __init__(self, spec, alleys=None, include_outer=False, sensor_timeout=0.5,
                 follower_kw=None, turn_kw=None, detour='ask', stall_time=3.0, gps_timeout=3.0,
                 route=None, history=None):
        """route: drive this route as it is (e.g. recorded_route.build) instead of planning one
        from the vineyard file and the first GPS fix.
        history: odometry and GPS from before the start, [('o', x, y, yaw) | ('g', lat, lon, rtk)],
        oldest first (e.g. the operator driving it back to the start). They are played into the
        pose estimator first, so a straight stretch of that drive already gives the heading."""
        self.spec = spec
        self.history = history or []
        self.fixed_route = route
        self.alleys = alleys
        self.include_outer = include_outer
        self.sensor_timeout = sensor_timeout
        self.follower_kw, self.turn_kw = follower_kw, turn_kw
        self.detour = detour
        self.state = 'idle'
        self.mission = None
        self.route = None
        self.pause_reason = None
        self.odom = None
        self.t_odom = self.t_scan = None
        self.estop = False
        self.sensor_problem = None
        self.t = 0.0
        self.stall_time, self.gps_timeout = stall_time, gps_timeout
        self.t_gps = None
        self._stall = None          # (t, x, y) where the odometry was when it started driving
        self._one_sided = None      # (t, side) since when the LiDAR sees only one row in an alley
        self._frozen_at = None      # runner time when the mission stopped driving (paused / failed)
        self._frozen_total = 0.0    # s it stood still in all, see mission_time()

    def mission_time(self, t=None):
        """The Mission's clock: runner time without the time it stood paused or failed. Nothing
        the Mission remembers by time (the headland map of the last 12 s of LiDAR, how long it has
        been blocked, when it last saw the rows) ages while it waits for the operator, so it goes
        on after a STOP exactly as if it had not stopped. Its event log uses this clock too."""
        t = self.t if t is None else t
        if self._frozen_at is not None:
            t = min(t, self._frozen_at)
        return t - self._frozen_total

    def _freeze(self):
        if self._frozen_at is None:
            self._frozen_at = self.t

    def _thaw(self):
        if self._frozen_at is not None:
            self._frozen_total += self.t - self._frozen_at
            self._frozen_at = None

    # ── operator commands ─────────────────────────────────────────────────────
    def start(self):
        if self.state in ('running', 'waiting_gps', 'paused'):
            return False, f'already {self.state}'
        if self.estop:
            return False, 'e-stop is pressed'
        self.mission = None
        self._frozen_at, self._frozen_total = None, 0.0
        self.state = 'waiting_gps'
        return True, 'started: waiting for GPS'

    def pause(self, reason='operator'):
        if self.state not in ('running', 'waiting_gps'):
            return False, f'not running ({self.state})'
        self.state, self.pause_reason = 'paused', reason
        if self.mission:
            self.mission._event(self.mission_time(), f'paused ({reason})')
        self._freeze()
        return True, f'paused ({reason})'

    def resume(self):
        if self.estop:
            return False, 'e-stop is pressed'
        if self.state == 'paused':
            self.state = 'running' if self.mission else 'waiting_gps'
            self.pause_reason = None
            self._stall = self._one_sided = None
            self.sensor_problem = None
            self._thaw()
            if self.mission:
                self.mission._event(self.mission_time(), 'resumed')
            return True, 'resumed'
        if self.state == 'failed' and self.mission and self.mission.retry():
            self._thaw()
            self._stall = self._one_sided = None
            self.state = 'running'
            return True, f'retrying: {self.mission.phase}'
        return False, f'nothing to resume ({self.state})'

    def answer(self, choice):
        """Operator's answer when the rover is blocked in an alley: 'detour' (go around with A*),
        'skip' (leave this alley for the end) or 'wait'."""
        m = self.mission
        if m is None or m.question is None:
            return False, 'no question pending'
        options = m.question['options']
        if choice not in options:
            return False, f'"{choice}" is not possible now (options: {", ".join(options)})'
        m.answer(choice)
        return True, choice

    def stop(self):
        self.state = 'stopped'
        return True, 'stopped'

    # ── sensors ───────────────────────────────────────────────────────────────
    def on_odom(self, x, y, yaw, t):
        self.odom, self.t_odom, self.t = (x, y, yaw), t, t
        if self.mission:
            self.mission.on_odom(x, y, yaw)

    def on_gps(self, lat, lon, rtk, t):
        self.t = self.t_gps = t
        if self.state == 'waiting_gps' and self.odom is not None:
            if self.fixed_route is not None:
                self.route = self.fixed_route
            else:
                o = self.spec['origin']
                start = to_local(lat, lon, o['lat'], o['lon'])
                self.route = plan_route(self.spec, start=start, include_outer=self.include_outer)
            self.mission = Mission(self.spec, self.route, self.follower_kw, self.turn_kw, self.alleys,
                                   detour=self.detour)
            if self.history:
                o = self.spec['origin']
                est = PoseEstimator(o['lat'], o['lon'])
                for kind, a, b, c in self.history:
                    est.update_odom(a, b, c) if kind == 'o' else est.update_gps(a, b, c)
                if est.heading_known:          # otherwise start fresh: a position without heading lags
                    self.mission.est = est
                    self.mission._event(self.mission_time(t), 'heading known from the drive to the start')
            self.mission.on_odom(*self.odom)
            self.state = 'running'
        if self.mission:
            self.mission.on_gps(lat, lon, rtk)

    def on_estop(self, pressed, t):
        self.t = t
        if pressed and not self.estop and self.state in ('running', 'waiting_gps'):
            self.pause('e-stop')
        self.estop = pressed

    def on_scan(self, points, t):
        """Returns the (v, w) command for this scan."""
        self.t, self.t_scan = t, t
        if self.state != 'running' or self.estop:
            return 0.0, 0.0
        if self.t_odom is None or t - self.t_odom > self.sensor_timeout:
            self.sensor_problem = 'no odometry'
            return 0.0, 0.0
        self.sensor_problem = None
        if self._lidar_one_sided(points, t):
            return 0.0, 0.0
        v, w = self.mission.on_scan(points, self.mission_time(t))
        if self.mission.phase in ('done', 'failed'):
            self.state = self.mission.phase
            self._freeze()
            return 0.0, 0.0
        if self._stalled(v, t):
            return 0.0, 0.0
        return v, w

    def _lidar_one_sided(self, points, t, hold=2.0):
        """In an alley there are vines on both sides. Seeing plenty on one side and nothing at all
        on the other for `hold` s means half the LiDAR is covered (mud, a leaf): the turns would
        then be blind on that side, so pause."""
        m = self.mission
        leg = m.legs[m.leg_i]
        if (m.phase != 'alley' or None in leg.get('between', ())   # outer lane: one row only
                or m.rows_both_scans < 30 or m.follower.state == 'gps_lane'):
            # only where both rows were really seen in this alley (3 s): with no rows at all
            # (a parking lot) one side seeing a car is not a covered LiDAR
            self._one_sided = None
            return False
        pose = m.est.pose()
        if pose is None or not m.est.has_position:
            return False
        along, _, length = alley_position(leg, pose[0], pose[1])
        if not 3.0 < along < length - 5.0:      # near the ends one row may stop before the other
            self._one_sided = None
            return False
        left = sum(1 for x, y in points if 0.3 < y < 3.0 and -2.0 < x < 4.0)
        right = sum(1 for x, y in points if -3.0 < y < -0.3 and -2.0 < x < 4.0)
        side = 'left' if left == 0 and right >= 15 else 'right' if right == 0 and left >= 15 else None
        if side is None:
            self._one_sided = None
            return False
        if self._one_sided is None or self._one_sided[1] != side:
            self._one_sided = (t, side)
            return False
        if t - self._one_sided[0] < hold:
            return False
        self.sensor_problem = f'LiDAR sees nothing on the {side} (covered?)'
        self.pause('LiDAR half blind')
        self._one_sided = None
        return True

    def _stalled(self, v, t):
        """Driving, but the odometry says it isn't moving: pause instead of pushing on blind."""
        if abs(v) < 0.1:
            self._stall = None
            return False
        x, y, _ = self.odom
        if self._stall is None:
            self._stall = (t, x, y)
            return False
        if t - self._stall[0] < self.stall_time:
            return False
        if math.hypot(x - self._stall[1], y - self._stall[2]) < 0.05:
            self.sensor_problem = 'odometry not moving while driving (encoder fault or tracks stuck)'
            self.pause('odometry not moving')
            self._stall = None
            return True
        self._stall = (t, x, y)
        return False

    def warnings(self, t):
        """Problems it can drive on with (shown, not acted on)."""
        out = []
        if self.state == 'running' and (self.t_gps is None or t - self.t_gps > self.gps_timeout):
            out.append('no GPS: steering by the rows and odometry')
        elif self.mission and self.mission.est.gps_disagree:
            out.append(f'GPS is {self.mission.est.gps_disagree:.1f} m off the rows: ignoring it')
        return out

    def check_sensors(self, t):
        """Call regularly (e.g. 10 Hz). True if the rover must stand still because a sensor
        went quiet; the caller should then send a zero command."""
        if self.state != 'running':
            return False
        if self.t_scan is not None and t - self.t_scan > self.sensor_timeout:
            self.sensor_problem = 'no LiDAR scan'
            return True
        return False

    # ── reporting ─────────────────────────────────────────────────────────────
    def status(self):
        d = {'state': self.state, 'estop': self.estop}
        if self.pause_reason and self.state == 'paused':
            d['pause_reason'] = self.pause_reason
        if self.sensor_problem:
            d['sensor_problem'] = self.sensor_problem
        if self.warnings(self.t):
            d['warnings'] = self.warnings(self.t)
        if self.mission:
            d['mission'] = self.mission.status()
            d['events'] = self.mission.log[-5:]
        return d
