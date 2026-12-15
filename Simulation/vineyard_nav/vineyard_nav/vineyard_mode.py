"""
"Vineyard navigation" mode of the control app: record a route with GPS waypoints, then drive it
with the full mission (MissionRunner: GPS to reach and line up with each alley, LiDAR row
following inside, A* headland turns, A* detour / skip / wait when blocked, obstacle stop).
Plain Python: the ROS node (vineyard_node.py) and the laptop simulator (vineyard_mode_sim.py)
both use it, with the same web page (the control app, port 8080, API in vineyard_web.py).

  1. record   drive by hand; at the start and the end of every alley press "Add waypoint": the
              GPS fixes are averaged while the rover stands still (`average_seconds`). If the GPS
              had RTK fixed in the last 2 minutes, it waits (up to `rtk_wait` s) for 3 s of RTK
              fixed fixes: a waypoint in RTK float can be half a metre off, and the turns at the
              alley ends are planned from these points
  2. save     the waypoints as a named route (list / load / delete them later)
  3. run      drive back to waypoint 1 by hand, facing down alley 1, press "Run navigation"

Waypoints come in pairs (start, end) per alley, see recorded_route.py.

Safety, on top of the MissionRunner's own checks (no LiDAR / odometry, stalled tracks, e-stop):
  - STOP, "Manual", a hidden or closed page: the mission pauses at once (motors to zero). Run
    navigation continues it from where it is ("Start over" begins at alley 1 again)
  - the page must keep polling /state while driving (`heartbeat_timeout`), or it pauses
  - no e-stop signal from the Robot Brain bridge for `estop_timeout` s: refuses to run / pauses
  - it only starts with a recent GPS fix, LiDAR scan and odometry
"""
import math
from collections import deque

from vineyard_nav import recorded_route
from vineyard_nav.geo import to_local
from vineyard_nav.route import RouteError
from vineyard_nav.runner import MissionRunner

DEFAULTS = {
    'average_seconds': 3.0,     # s of GPS fixes averaged per waypoint
    'min_fixes': 5,
    'still_distance': 0.03,     # m: odometry movement that restarts the averaging
    'still_angle': 2.0,         # deg
    'rtk_wait': 20.0,           # s: wait this long for RTK fixed (if it had it recently)
    'average_timeout': 30.0,    # s: give up if it never stands still / no fixes come
    'heartbeat_timeout': 1.0,   # s without the page polling: pause
    'estop_timeout': 1.0,       # s without an e-stop message: pause / refuse to run
    'start_timeout': 1.0,       # s: GPS, LiDAR and odometry must be this fresh to run
    'start_rtk_age': 10.0,      # s: Run needs an RTK fix (fixed or float) this recent; later outages are fine
    'history': 120.0,           # s of odometry + GPS from before Run (the drive back) given to the mission
    'alley_width': 2.2,         # m, see recorded_route
    'headland_offset': 2.0,
    'detour': 'ask',            # blocked in an alley: 'ask' the operator, 'auto' or 'off'
}
ACTIVE = ('waiting_gps', 'running', 'paused')


class VineyardMode:
    def __init__(self, route_dir=recorded_route.ROUTE_DIR, require_heartbeat=True, require_estop_signal=True,
                 runner_kw=None, **params):
        unknown = set(params) - set(DEFAULTS)
        if unknown:
            raise TypeError(f'unknown parameters: {sorted(unknown)}')
        self.p = dict(DEFAULTS)
        self.p.update(params)
        self.route_dir = route_dir
        self.require_heartbeat, self.require_estop_signal = require_heartbeat, require_estop_signal
        self.runner_kw = runner_kw or {}
        self.waypoints = []
        self.route_name = None
        self.dirty = False                 # waypoints changed since the last save / load
        self.averaging = None              # {'t0', 'fixes', 'odom'} while adding a waypoint
        self.runner = None
        self.plan = self.plan_error = None
        self.message = 'Drive to the start of alley 1 and press Add waypoint'
        self.t = 0.0
        self.gps = None                    # (lat, lon, quality, t)
        self.track = deque(maxlen=600)     # recent GPS positions (lat, lon)
        self.origin = None                 # (lat, lon) the map is drawn around
        self.odom = None
        self.t_odom = self.t_scan = self.t_heartbeat = self.t_estop = None
        self.estop = False
        self.points = []                   # last scan, rover frame
        self.cmd = (0.0, 0.0)
        self._gps_heading = None           # (yaw, t) from the GPS track while recording
        self._t_rtk_fixed = None           # when the last RTK fixed fix came
        self._t_rtk = None                 # when the last RTK fix (fixed or float) came
        self.history = deque()             # (t, 'o', x, y, yaw) / (t, 'g', lat, lon, rtk) before Run

    # ── recording ─────────────────────────────────────────────────────────────
    @property
    def navigating(self):
        return self.runner is not None and self.runner.state in ACTIVE

    def add_waypoint(self, t):
        if self.navigating:
            return False, 'stop the navigation first'
        if self.averaging:
            return False, 'already averaging the GPS'
        if self.gps is None or t - self.gps[3] > 2.0:
            return False, 'no GPS fix'
        self._end_mission()
        self.averaging = {'t0': t, 'fixes': [], 'odom': self.odom, 'started': t,
                          'want_fixed': self._t_rtk_fixed is not None and t - self._t_rtk_fixed < 120.0}
        self.message = f'Waypoint {len(self.waypoints) + 1} ({recorded_route.describe(len(self.waypoints))}): ' \
                       'averaging the GPS, keep still'
        return True, self.message

    def _average_step(self, t):
        a = self.averaging
        if a is None:
            return
        p = self.p
        if t - a['started'] > p['average_timeout']:
            self.averaging = None
            self.message = 'Waypoint NOT added: the rover did not stand still / no GPS fixes'
            return
        if self.odom is not None and a['odom'] is not None:
            dx, dy = self.odom[0] - a['odom'][0], self.odom[1] - a['odom'][1]
            dyaw = abs(math.atan2(math.sin(self.odom[2] - a['odom'][2]), math.cos(self.odom[2] - a['odom'][2])))
            if math.hypot(dx, dy) > p['still_distance'] or math.degrees(dyaw) > p['still_angle']:
                a.update(t0=t, fixes=[], odom=self.odom)       # it moved: start again from here
                self.message = 'The rover moved: averaging again, keep still'
                return
        elif a['odom'] is None:
            a['odom'] = self.odom
        if (a['want_fixed'] and t - a['started'] < p['rtk_wait']
                and any(f[2] != 'rtk_fixed' for f in a['fixes'])):
            a.update(t0=t, fixes=[])                            # wait for a clean RTK fixed window
            q = {'rtk_float': 'RTK float', 'single': 'no RTK'}.get(self.gps[2] if self.gps else None, 'no fix')
            self.message = f'Waiting for RTK fixed (the GPS is in {q} now): keep still'
            return
        if t - a['t0'] < p['average_seconds'] or len(a['fixes']) < p['min_fixes']:
            return
        wp = recorded_route.average(a['fixes'])
        self.averaging = None
        i = len(self.waypoints)
        self.waypoints.append(wp)
        self.dirty = True
        self._replan()
        if self.origin is None or i == 0:
            self.origin = (wp['lat'], wp['lon'])
        q = {'rtk_fixed': 'RTK', 'rtk_float': 'RTK float!', 'single': 'NO RTK!'}.get(wp['quality'], wp['quality'])
        self.message = (f'Waypoint {i + 1} added: {recorded_route.describe(i)} ({wp["samples"]} fixes, '
                        f'±{wp["spread"]:.2f} m, {q}). Next: {recorded_route.describe(i + 1)}')

    def undo_waypoint(self):
        if self.navigating:
            return False, 'stop the navigation first'
        if self.averaging:
            self.averaging = None
            self.message = 'Waypoint cancelled'
            return True, self.message
        if not self.waypoints:
            return False, 'no waypoints'
        self._end_mission()
        self.waypoints.pop()
        self.dirty = True
        self._replan()
        self.message = f'Last waypoint removed. Next: {recorded_route.describe(len(self.waypoints))}'
        return True, self.message

    def clear_waypoints(self):
        if self.navigating:
            return False, 'stop the navigation first'
        self._end_mission()
        self.averaging = None
        self.waypoints, self.route_name, self.dirty = [], None, False
        self._replan()
        self.message = 'New route: drive to the start of alley 1 and press Add waypoint'
        return True, self.message

    def _replan(self):
        self.plan = self.plan_error = None
        if len(self.waypoints) < 2:
            return
        try:
            spec, route = recorded_route.build(self.waypoints, self.route_name or 'recorded',
                                               alley_width=self.p['alley_width'],
                                               headland_offset=self.p['headland_offset'])
            self.plan = (spec, route)
        except RouteError as e:
            self.plan_error = str(e)

    # ── route files ───────────────────────────────────────────────────────────
    def save_route(self, name):
        if len(self.waypoints) < 2:
            return False, 'nothing to save: record at least one alley (2 waypoints)'
        try:
            path = recorded_route.save(self.route_dir, name, self.waypoints,
                                       {k: self.p[k] for k in ('alley_width', 'headland_offset')})
        except (OSError, ValueError) as e:
            return False, f'not saved: {e}'
        self.route_name, self.dirty = recorded_route.check_name(name), False
        self._replan()
        self.message = f'Route "{self.route_name}" saved ({len(self.waypoints) // 2} alleys) → {path}'
        return True, self.message

    def list_routes(self):
        return recorded_route.list_routes(self.route_dir)

    def load_route(self, name):
        if self.navigating:
            return False, 'stop the navigation first'
        try:
            data = recorded_route.load(self.route_dir, name)
        except (OSError, ValueError) as e:
            return False, f'cannot load "{name}": {e}'
        self._end_mission()
        self.averaging = None
        self.waypoints = [{k: w[k] for k in ('lat', 'lon', 'samples', 'spread', 'quality') if k in w}
                          for w in data['waypoints']]
        self.route_name, self.dirty = recorded_route.check_name(name), False
        if self.waypoints:
            self.origin = (self.waypoints[0]['lat'], self.waypoints[0]['lon'])
        self._replan()
        self.message = f'Route "{self.route_name}" loaded: {len(self.waypoints) // 2} alleys. ' \
                       'Drive to waypoint 1, facing down alley 1, then Run navigation'
        return True, self.message

    def delete_route(self, name):
        try:
            recorded_route.delete(self.route_dir, name)
        except (OSError, ValueError) as e:
            return False, f'cannot delete "{name}": {e}'
        if self.route_name == name:
            self.route_name, self.dirty = None, True
        self.message = f'Route "{name}" deleted'
        return True, self.message

    # ── navigation ────────────────────────────────────────────────────────────
    def run(self, t, restart=False):
        """Run navigation: start the route, or continue a paused / failed one."""
        r = self.runner
        if r is not None and r.state in ('running', 'waiting_gps'):
            return False, f'already {r.state}'
        problem = self._problem(t, starting=True)
        if problem:
            self.message = f'cannot run: {problem}'
            return False, self.message
        if r is not None and not restart and r.state in ('paused', 'failed'):
            ok, msg = r.resume()
            self.message = 'continuing the route' if ok else f'cannot continue: {msg}'
            return ok, self.message
        if self.averaging:
            return False, 'wait until the waypoint is added'
        if self.plan is None:
            self.message = 'cannot run: ' + (self.plan_error or 'record at least one alley (2 waypoints)')
            return False, self.message
        spec, route = self.plan
        self.runner = MissionRunner(spec, route=route, detour=self.p['detour'],
                                    history=[e[1:] for e in self.history], **self.runner_kw)
        if self.odom is not None:
            self.runner.on_odom(*self.odom, self.t_odom)
        ok, msg = self.runner.start()
        self.message = f'running "{self.route_name or "unsaved route"}": {route["summary"]["alleys"]} alleys' \
            if ok else f'cannot run: {msg}'
        return ok, self.message

    def stop(self, reason='STOP pressed'):
        """Motors to zero at once. A running route is paused, so Run navigation continues it.
        A waypoint being averaged carries on (the rover stands still for it anyway; Undo cancels)."""
        self.cmd = (0.0, 0.0)
        r = self.runner
        if r is not None and r.state in ('running', 'waiting_gps'):
            r.pause(reason)
            self.message = f'paused: {reason}. Run navigation continues the route'
            return True, self.message
        return True, 'stopped'

    def answer(self, choice):
        """Blocked in an alley: 'detour' | 'skip' | 'wait'."""
        if self.runner is None:
            return False, 'not navigating'
        if self.estop and choice == 'detour':
            return False, 'e-stop is pressed'
        ok, msg = self.runner.answer(choice)
        if ok:
            self.message = {'detour': 'going around the obstacle (A*)', 'skip': 'skipping this alley',
                            'wait': 'waiting for the obstacle to go away'}.get(choice, msg)
        return ok, msg

    def _end_mission(self):
        if self.runner is not None and self.runner.state not in ACTIVE:
            self.runner = None

    def _problem(self, t, starting=False):
        p = self.p
        if self.estop:
            return 'e-stop is pressed'
        if self.require_estop_signal and (self.t_estop is None or t - self.t_estop > p['estop_timeout']):
            return 'no e-stop signal (is the Robot Brain bridge running?)'
        if self.require_heartbeat and (self.t_heartbeat is None or t - self.t_heartbeat > p['heartbeat_timeout']):
            return 'web page not connected'
        if starting:
            limit = p['start_timeout']
            if self.gps is None or t - self.gps[3] > limit:
                return 'no GPS fix'
            # where it starts must be known well; outages later on are bridged by the rows / odometry
            if self._t_rtk is None or t - self._t_rtk > p['start_rtk_age']:
                return f'no RTK (fixed or float) in the last {p["start_rtk_age"]:.0f} s: wait for RTK'
            if self.t_scan is None or t - self.t_scan > limit:
                return 'no LiDAR scan'
            if self.t_odom is None or t - self.t_odom > limit:
                return 'no odometry'
        return None

    def heartbeat(self, t):
        self.t_heartbeat = t

    # ── sensors ───────────────────────────────────────────────────────────────
    def on_gps(self, lat, lon, quality, t):
        """quality: 'rtk_fixed', 'rtk_float' or 'single'."""
        self.t = t
        self.gps = (lat, lon, quality, t)
        if quality == 'rtk_fixed':
            self._t_rtk_fixed = t
        if quality in ('rtk_fixed', 'rtk_float'):
            self._t_rtk = t
        self._remember(t, ('g', lat, lon, quality == 'rtk_fixed'))
        if self.origin is None:
            self.origin = (lat, lon)
        if not self.track or math.hypot(*to_local(lat, lon, *self.track[-1])) > 0.1:
            self.track.append((lat, lon))
            self._update_gps_heading(t)
        if self.averaging is not None:
            self.averaging['fixes'].append((lat, lon, quality))
            self._average_step(t)
        if self.runner is not None:
            self.runner.on_gps(lat, lon, quality == 'rtk_fixed', t)

    def _update_gps_heading(self, t):
        """While recording: the rover's heading from the last ~1 m of GPS track (drawing only)."""
        if len(self.track) < 2:
            return
        lat, lon = self.track[-1]
        for plat, plon in reversed(list(self.track)[:-1]):
            dx, dy = to_local(lat, lon, plat, plon)
            if math.hypot(dx, dy) >= 1.0:
                self._gps_heading = (math.atan2(dy, dx), t)
                return

    def _remember(self, t, event):
        """Keep the last `history` s of odometry and GPS while no route runs: the drive back to the
        start then already gives the mission its heading, so it need not drive straight blind to
        find it."""
        if self.navigating:
            return
        h = self.history
        h.append((t,) + event)
        while h and t - h[0][0] > self.p['history']:
            h.popleft()

    def on_odom(self, x, y, yaw, t):
        self.odom, self.t_odom, self.t = (x, y, yaw), t, t
        self._remember(t, ('o', x, y, yaw))
        if self.runner is not None:
            self.runner.on_odom(x, y, yaw, t)
        if self.averaging is not None:
            self._average_step(t)

    def on_estop(self, pressed, t):
        self.t_estop, self.t = t, t
        pressed = bool(pressed)
        if pressed and not self.estop:
            self.cmd = (0.0, 0.0)
            if self.navigating:
                self.message = 'e-stop pressed: paused. Release it, then Run navigation continues'
        self.estop = pressed
        if self.runner is not None:
            self.runner.on_estop(pressed, t)

    def on_scan(self, points, t):
        """Returns the (v, w) to send to the motors for this scan."""
        self.t_scan, self.t = t, t
        self.points = points
        r = self.runner
        if r is None or r.state != 'running':
            self.cmd = (0.0, 0.0)
            return self.cmd
        problem = self._problem(t)
        if problem:
            self.stop(problem)
            return self.cmd
        was = r.state
        v, w = r.on_scan(points, t)
        if r.state != was:
            self.message = {'done': 'route done', 'failed': f'stopped: {r.mission.reason if r.mission else ""}',
                            'paused': f'paused: {r.pause_reason}'}.get(r.state, r.state)
        self.cmd = (v, w) if r.state == 'running' else (0.0, 0.0)
        return self.cmd

    def check(self, t):
        """Call often (e.g. 20 Hz). True if the motors must get a zero command now."""
        self.t = t
        self._average_step(t)
        r = self.runner
        if r is None or r.state not in ('running', 'waiting_gps'):
            return False
        problem = self._problem(t)
        if problem:
            self.stop(problem)
            return True
        if r.check_sensors(t):
            self.cmd = (0.0, 0.0)
            return True
        return False

    @property
    def state(self):
        if self.runner is not None:
            return self.runner.state
        return 'averaging' if self.averaging else 'recording'

    # ── reporting ─────────────────────────────────────────────────────────────
    def _local(self, lat, lon):
        return to_local(lat, lon, *self.origin)

    def label(self):
        r = self.runner
        if r is None:
            return 'AVERAGING GPS · keep still' if self.averaging else 'RECORDING'
        m = r.mission
        if r.state == 'paused':
            return 'PAUSED' + (f' ({r.pause_reason})' if r.pause_reason else '')
        if r.state == 'waiting_gps':
            return 'STARTING · waiting for GPS'
        if r.state != 'running' or m is None:
            return r.state.upper()
        n = len(m.legs)
        alley = m.legs[min(m.leg_i, n - 1)]['alley']
        if m.question:
            return f'ALLEY {alley} · BLOCKED · answer below'
        return {
            'start': 'STARTING',
            'calibrate': 'FINDING THE HEADING (straight, GPS)',
            'alley': f'ALLEY {alley} ({m.leg_i + 1}/{n}) · ' + (
                'no rows: following the GPS line' if m.follower.state == 'gps_lane' else m.follower.state),
            'turn': f'TURN → alley {m.legs[min(m.leg_i + 1, n - 1)]["alley"]} (A*) · {m.turn.state if m.turn else ""}',
            'approach': f'TO ALLEY {alley} (A*) · {m.turn.state if m.turn else ""}',
            'detour': f'ALLEY {alley} · GOING AROUND (A*)',
            'exit': f'ALLEY {alley} · SKIPPING: driving back out',
        }.get(m.phase, m.phase.upper())

    def status(self, with_view=True):
        t = self.t

        def age(ts):
            return None if ts is None else round(t - ts, 2)
        r = self.runner
        d = {'state': self.state, 'label': self.label(), 'message': self.message, 'navigating': self.navigating,
             'estop': self.estop, 'cmd': [round(self.cmd[0], 3), round(self.cmd[1], 3)],
             'ages': {'gps': age(self.gps[3] if self.gps else None), 'scan': age(self.t_scan),
                      'odom': age(self.t_odom), 'estop': age(self.t_estop), 'page': age(self.t_heartbeat)},
             'gps': None if self.gps is None else {'quality': self.gps[2]},
             'route_name': self.route_name, 'dirty': self.dirty, 'count': len(self.waypoints),
             'next': recorded_route.describe(len(self.waypoints))}
        if self.averaging:
            a = self.averaging
            d['averaging'] = {'progress': round(min(1.0, (t - a['t0']) / self.p['average_seconds']), 2),
                              'fixes': len(a['fixes'])}
        if r is not None:
            st = r.status()
            if r.state == 'failed' and r.mission:
                d['reason'] = r.mission.reason
            if r.state == 'paused':
                d['reason'] = st.get('sensor_problem') or r.pause_reason
            if st.get('warnings'):
                d['warnings'] = st['warnings']
            m = st.get('mission')
            if m:
                d['mission'] = {k: m[k] for k in ('phase', 'alley', 'alley_index', 'alleys', 'alleys_done',
                                                  'distance') if k in m}
                if 'question' in m:
                    d['question'] = {k: m['question'][k] for k in ('text', 'options', 'alley')}
                if m.get('skipped'):
                    d['mission']['skipped'] = m['skipped']
            if r.mission:
                d['events'] = [f'{te:.0f} s  {text}' for te, text in r.mission.log[-6:]]
        if self.plan_error:
            d['plan_error'] = self.plan_error
        if self.plan:
            d['warnings'] = self.plan[1]['warnings'] + d.get('warnings', [])
            d['summary'] = self.plan[1]['summary']
        if with_view:
            d['view'] = self.view()
        return d

    def view(self, max_points=400):
        """What the page draws, in metres east / north of the map origin."""
        if self.origin is None:
            return {}
        rnd = lambda v: round(v, 2)  # noqa: E731
        out = {'waypoints': [], 'track': []}
        for i, w in enumerate(self.waypoints):
            x, y = self._local(w['lat'], w['lon'])
            r, alley = recorded_route.role(i)
            out['waypoints'].append({'x': rnd(x), 'y': rnd(y), 'role': r, 'alley': alley,
                                     'quality': w.get('quality'), 'spread': w.get('spread')})
        step = max(1, len(self.track) // 300)
        out['track'] = [[rnd(v) for v in self._local(*p)] for p in list(self.track)[::-step][::-1]]
        if self.plan:
            spec, route = self.plan

            def loc(p):
                return [rnd(v) for v in self._local(p['lat'], p['lon'])]
            out['rows'] = [loc(r['a']) + loc(r['b']) for r in spec['rows']]
            out['legs'] = [{'type': leg['type'], 'alley': leg.get('alley'), 'from': loc(leg['from']),
                            'to': loc(leg['to'])} for leg in route['legs']]
        if self.gps is not None:
            x, y = self._local(self.gps[0], self.gps[1])
            out['gps'] = [rnd(x), rnd(y)]
        rover = None
        m = self.runner.mission if self.runner else None
        if m is not None and m.est.has_position:
            px, py, pyaw = m.est.pose()
            ox, oy = self._local(m.est.lat0, m.est.lon0)     # mission frame -> map frame
            rover = {'x': rnd(px + ox), 'y': rnd(py + oy), 'yaw': round(pyaw, 3), 'known': m.est.heading_known}
            if m.phase in ('turn', 'approach', 'detour') and m.turn is not None and m.turn.path:
                out['path'] = [[rnd(a + ox), rnd(b + oy)] for a, b in m.turn.path]
            if m.question and m.question.get('path'):
                out['detour'] = [[rnd(a + ox), rnd(b + oy)] for a, b in m.question['path']]
            if m.est.heading_known and self.points:
                c, s = math.cos(pyaw), math.sin(pyaw)
                step = max(1, len(self.points) // max_points)
                out['scan'] = [[rnd(px + ox + c * x - s * y), rnd(py + oy + s * x + c * y)]
                               for x, y in self.points[::step] if math.hypot(x, y) < 12.0]
            out['leg'] = m.leg_i
        elif 'gps' in out:
            h = self._gps_heading
            rover = {'x': out['gps'][0], 'y': out['gps'][1],
                     'yaw': None if h is None else round(h[0], 3), 'known': False}
        if rover:
            out['rover'] = rover
            if self.waypoints:
                w0 = out['waypoints'][0]
                out['to_start'] = rnd(math.hypot(rover['x'] - w0['x'], rover['y'] - w0['y']))
        return out
