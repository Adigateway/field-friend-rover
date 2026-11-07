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
command is zero (and status says why) until they're back. The e-stop always pauses, and
driving only goes on after an explicit resume().
"""
from vineyard_nav.geo import to_local
from vineyard_nav.mission import Mission
from vineyard_nav.route import plan_route


class MissionRunner:
    def __init__(self, spec, alleys=None, include_outer=False, sensor_timeout=0.5,
                 follower_kw=None, turn_kw=None, detour='ask'):
        self.spec = spec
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

    # ── operator commands ─────────────────────────────────────────────────────
    def start(self):
        if self.state in ('running', 'waiting_gps', 'paused'):
            return False, f'already {self.state}'
        if self.estop:
            return False, 'e-stop is pressed'
        self.mission = None
        self.state = 'waiting_gps'
        return True, 'started: waiting for GPS'

    def pause(self, reason='operator'):
        if self.state not in ('running', 'waiting_gps'):
            return False, f'not running ({self.state})'
        self.state, self.pause_reason = 'paused', reason
        if self.mission:
            self.mission._event(self.t, f'paused ({reason})')
        return True, f'paused ({reason})'

    def resume(self):
        if self.estop:
            return False, 'e-stop is pressed'
        if self.state == 'paused':
            self.state = 'running' if self.mission else 'waiting_gps'
            self.pause_reason = None
            if self.mission:
                self.mission._event(self.t, 'resumed')
            return True, 'resumed'
        if self.state == 'failed' and self.mission and self.mission.retry():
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
        self.t = t
        if self.state == 'waiting_gps' and self.odom is not None:
            o = self.spec['origin']
            start = to_local(lat, lon, o['lat'], o['lon'])
            self.route = plan_route(self.spec, start=start, include_outer=self.include_outer)
            self.mission = Mission(self.spec, self.route, self.follower_kw, self.turn_kw, self.alleys,
                                   detour=self.detour)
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
        v, w = self.mission.on_scan(points, t)
        if self.mission.phase in ('done', 'failed'):
            self.state = self.mission.phase
            return 0.0, 0.0
        return v, w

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
        if self.mission:
            d['mission'] = self.mission.status()
            d['events'] = self.mission.log[-5:]
        return d
