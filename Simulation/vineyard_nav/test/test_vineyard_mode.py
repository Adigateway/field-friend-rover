"""The "Vineyard navigation" mode of the control app: route from recorded GPS waypoints
(recorded_route.py), the recorder / run / stop logic and its safety checks (vineyard_mode.py),
and whole recorded routes driven in the simulator (needs PYTHONPATH=../vineyard_sim).

  cd Simulation/vineyard_nav && PYTHONPATH=.:../vineyard_sim python3 -m unittest discover -s test -p 'test_vineyard_mode.py'
"""
import json
import math
import os
import tempfile
import unittest

from vineyard_nav import recorded_route
from vineyard_nav.geo import to_latlon, to_local
from vineyard_nav.route import RouteError, alley_position
from vineyard_nav.vineyard_mode import VineyardMode
from vineyard_nav.vineyard_web import VineyardWeb

try:
    from vineyard_sim.world import generate_spec  # noqa: F401
    HAVE_SIM = True
except ImportError:
    HAVE_SIM = False

LAT0, LON0 = 50.04565, 10.22114


def wp(x, y, quality='rtk_fixed'):
    lat, lon = to_latlon(x, y, LAT0, LON0)
    return {'lat': lat, 'lon': lon, 'samples': 15, 'spread': 0.02, 'quality': quality}


def snake(n, length=20.0, spacing=2.2):
    """Waypoints for n neighbouring alleys along y, driven up, down, up, ..."""
    out = []
    for k in range(n):
        x = 1.1 + k * spacing
        ends = [wp(x, 0.0), wp(x, length)]
        out += ends if k % 2 == 0 else ends[::-1]
    return out


def local(p):
    return to_local(p['lat'], p['lon'], LAT0, LON0)


class RecordedRouteTest(unittest.TestCase):
    def test_pairs_become_alleys_in_the_recorded_order(self):
        spec, route = recorded_route.build(snake(3))
        alleys = [leg for leg in route['legs'] if leg['type'] == 'alley']
        self.assertEqual([leg['alley'] for leg in alleys], [1, 2, 3])
        self.assertEqual([leg['type'] for leg in route['legs']], ['alley', 'turn', 'alley', 'turn', 'alley'])
        # entry/exit 2 m outside the recorded row ends, in the driving direction (x, y in the
        # legs are metres from waypoint 1, the route's origin)
        a1, a2 = alleys[0], alleys[1]
        self.assertAlmostEqual(local(a1['from'])[1], -2.0, places=2)
        self.assertAlmostEqual(local(a1['to'])[1], 22.0, places=2)
        self.assertAlmostEqual(local(a2['from'])[1], 22.0, places=2)    # alley 2 is driven back down
        self.assertAlmostEqual(local(a2['to'])[1], -2.0, places=2)
        self.assertAlmostEqual(local(route['legs'][1]['to'])[0], 3.3, places=2)
        self.assertAlmostEqual(a2['from']['x'], 2.2, places=2)
        # the mission's row length is the distance between the two waypoints
        self.assertAlmostEqual(alley_position(a1, 1.1, 0.0)[2], 20.0, places=2)

    def test_rows_lie_between_the_alleys(self):
        spec, route = recorded_route.build(snake(3))
        self.assertEqual(len(spec['rows']), 4)                    # 3 alleys: shared rows merged
        xs = sorted(round(local(r['a'])[0], 2) for r in spec['rows'])
        for got, want in zip(xs, [0.0, 2.2, 4.4, 6.6]):
            self.assertAlmostEqual(got, want, places=2)
        self.assertAlmostEqual(route['settings']['alley_width'], 2.2, places=2)
        for r in spec['rows']:
            (ax, ay), (bx, by) = local(r['a']), local(r['b'])
            self.assertAlmostEqual(min(ay, by), 0.0, places=2)
            self.assertAlmostEqual(max(ay, by), 20.0, places=2)

    def test_one_alley_gets_the_default_width(self):
        spec, route = recorded_route.build([wp(5.0, 0.0), wp(5.0, 15.0)], alley_width=2.5)
        xs = sorted(local(r['a'])[0] for r in spec['rows'])
        self.assertAlmostEqual(xs[0], 3.75, places=2)
        self.assertAlmostEqual(xs[1], 6.25, places=2)

    def test_rows_at_any_heading(self):
        h = math.radians(37)
        pts = []
        for k in range(2):
            x0, y0 = k * 2.2 * math.cos(h), -k * 2.2 * math.sin(h)
            ends = [(x0, y0), (x0 + 18 * math.sin(h), y0 + 18 * math.cos(h))]
            pts += ends if k % 2 == 0 else ends[::-1]
        spec, route = recorded_route.build([wp(x, y) for x, y in pts])
        self.assertEqual(len(spec['rows']), 3)
        self.assertAlmostEqual(route['settings']['alley_width'], 2.2, places=2)

    def test_unpaired_waypoint_is_left_out(self):
        spec, route = recorded_route.build(snake(2) + [wp(5.5, 0.0)])
        self.assertEqual(route['summary']['alleys'], 2)
        self.assertIn('no end yet', route['warnings'][0])

    def test_bad_routes(self):
        with self.assertRaises(RouteError):
            recorded_route.build([wp(0, 0)])
        with self.assertRaises(RouteError):
            recorded_route.build([wp(0, 0), wp(0, 1.5)])            # start and end 1.5 m apart

    def test_average(self):
        fixes = [(LAT0, LON0, 'rtk_fixed'), (LAT0 + 1e-6, LON0, 'rtk_float'), (LAT0 - 1e-6, LON0, 'rtk_fixed')]
        w = recorded_route.average(fixes)
        self.assertAlmostEqual(w['lat'], LAT0, places=8)
        self.assertEqual(w['quality'], 'rtk_float')                # the worst fix counts
        self.assertAlmostEqual(w['spread'], 0.11, places=2)
        self.assertEqual(w['samples'], 3)

    def test_files(self):
        d = tempfile.mkdtemp()
        path = recorded_route.save(d, 'block A', snake(2))
        with open(path) as f:
            data = json.load(f)
        self.assertEqual(data['kind'], 'vineyard_route')
        self.assertEqual([w['role'] for w in data['waypoints']], ['start', 'end', 'start', 'end'])
        self.assertIn('lat', data['waypoints'][0])                 # gps_waypoints format
        self.assertEqual(recorded_route.list_routes(d)[0]['alleys'], 2)
        self.assertEqual(len(recorded_route.load(d, 'block A')['waypoints']), 4)
        for bad in ('../x', 'a/b', '', '.hidden'):
            with self.assertRaises(ValueError):
                recorded_route.save(d, bad, snake(1))
        recorded_route.delete(d, 'block A')
        self.assertEqual(recorded_route.list_routes(d), [])


class ReturningRtkTest(unittest.TestCase):
    """After a long outage without rows the estimate may be metres off; RTK must win again."""

    def est(self, offset):
        from vineyard_nav.localization import PoseEstimator
        e = PoseEstimator(LAT0, LON0)
        e.update_odom(0.0, 0.0, 0.0)
        e.update_gps(LAT0, LON0, True)
        e.heading_known = True
        e.dx += offset                                           # it drifted `offset` m east
        return e

    def test_agreeing_rtk_fixes_win(self):
        e = self.est(3.0)
        for _ in range(9):
            e.update_gps(LAT0, LON0, True)
        self.assertAlmostEqual(e.pose()[0], 3.0, places=6)       # still ignored: could be multipath
        for _ in range(40):
            e.update_gps(LAT0, LON0, True)
        self.assertLess(abs(e.pose()[0]), 0.1)

    def test_jumping_fixes_are_still_ignored(self):
        e = self.est(3.0)
        for i in range(40):
            lat, lon = to_latlon(3.0 + 4.0 * (-1) ** i, 0.0, LAT0, LON0)  # 4 m off, jumping side to side
            e.update_gps(lat, lon, True)
        self.assertAlmostEqual(e.pose()[0], 3.0, places=6)

    def test_not_while_the_rows_correct_it(self):
        e = self.est(3.0)
        for _ in range(40):
            e.fixes_since_rows = 0                               # rows seen every fix (in an alley)
            e.update_gps(LAT0, LON0, True)
        self.assertAlmostEqual(e.pose()[0], 3.0, places=6)


class Feed:
    """Sensors for VineyardMode without a simulator: a rover standing (or moving) at (x, y)."""

    def __init__(self, mode, x=1.1, y=-1.0):
        self.mode, self.x, self.y, self.t = mode, x, y, 0.0
        self.odom = [0.0, 0.0, 0.0]

    def step(self, dt=0.1, gps=True, quality='rtk_fixed'):
        self.t += dt
        m, t = self.mode, self.t
        m.heartbeat(t)
        m.on_estop(False, t)
        m.on_odom(*self.odom, t)
        if gps and round(self.t * 10) % 2 == 0:               # 5 Hz
            lat, lon = to_latlon(self.x, self.y, LAT0, LON0)
            m.on_gps(lat, lon, quality, t)
        m.check(t)
        return m.on_scan([], t)

    def run(self, seconds, **kw):
        for _ in range(int(round(seconds / 0.1))):
            self.step(**kw)


class VineyardModeTest(unittest.TestCase):
    def mode(self, **kw):
        return VineyardMode(route_dir=tempfile.mkdtemp(), **kw)

    def test_waypoint_is_averaged_while_standing_still(self):
        m = self.mode()
        f = Feed(m, 1.1, 0.0)
        f.run(1.0)
        self.assertTrue(m.add_waypoint(f.t)[0])
        f.run(1.5)
        f.odom[0] += 0.2                                        # it moved: start again
        f.run(2.0)
        self.assertEqual(len(m.waypoints), 0)
        self.assertEqual(m.state, 'averaging')
        f.run(1.5)
        self.assertEqual(len(m.waypoints), 1)
        x, y = local(m.waypoints[0])
        self.assertAlmostEqual(x, 1.1, places=2)
        self.assertEqual(m.status()['next'], 'end of alley 1')

    def test_stop_does_not_cancel_the_averaging(self):
        m = self.mode()
        f = Feed(m)
        f.run(1.0)
        m.add_waypoint(f.t)
        f.run(1.0)
        m.stop('web page hidden')                               # e.g. the page went to the background
        f.run(2.5)
        self.assertEqual(len(m.waypoints), 1)

    def test_waits_for_rtk_fixed(self):
        m = self.mode()
        f = Feed(m, 1.1, 0.0)
        f.run(1.0)                                              # RTK fixed so far
        self.assertTrue(m.add_waypoint(f.t)[0])
        f.run(5.0, quality='rtk_float')                         # dropped to float: keeps waiting
        self.assertEqual(len(m.waypoints), 0)
        self.assertIn('RTK fixed', m.message)
        f.run(3.5)
        self.assertEqual(m.waypoints[0]['quality'], 'rtk_fixed')

    def test_takes_float_after_waiting(self):
        m = self.mode()
        f = Feed(m)
        f.run(1.0)
        m.add_waypoint(f.t)
        f.run(24.0, quality='rtk_float')
        self.assertEqual(len(m.waypoints), 1)
        self.assertEqual(m.waypoints[0]['quality'], 'rtk_float')

    def test_no_rtk_at_all_does_not_wait(self):
        m = self.mode()
        f = Feed(m)
        f.run(1.0, quality='single')
        m.add_waypoint(f.t)
        f.run(3.5, quality='single')
        self.assertEqual(len(m.waypoints), 1)

    def test_no_gps_no_waypoint(self):
        m = self.mode()
        f = Feed(m)
        f.run(1.0, gps=False)
        self.assertFalse(m.add_waypoint(f.t)[0])

    def recorded(self, m, f, n=2):
        m.waypoints = snake(n)
        m._replan()
        m.origin = (m.waypoints[0]['lat'], m.waypoints[0]['lon'])

    def test_run_needs_a_route_and_the_sensors(self):
        m = self.mode()
        f = Feed(m)
        f.run(1.0)
        self.assertFalse(m.run(f.t)[0])                          # no route yet
        self.recorded(m, f)
        self.assertFalse(m.run(f.t + 5.0)[0])                    # no fresh sensors / page
        self.assertIn('e-stop signal', m.message)
        f.run(0.5)
        m.on_estop(True, f.t)
        self.assertFalse(m.run(f.t)[0])
        m.on_estop(False, f.t)
        m.t_scan = None
        self.assertFalse(m.run(f.t)[0])
        self.assertIn('LiDAR', m.message)
        f.run(0.3)
        ok, msg = m.run(f.t)
        self.assertTrue(ok, msg)
        f.run(0.3)
        self.assertEqual(m.state, 'running')

    def test_run_needs_rtk_only_at_the_start(self):
        m = self.mode()
        f = Feed(m)
        f.run(11.0, quality='single')
        self.recorded(m, f)
        ok, msg = m.run(f.t)
        self.assertFalse(ok)
        self.assertIn('RTK', msg)
        f.run(0.5, quality='rtk_float')                          # float is good enough to start
        self.assertTrue(m.run(f.t)[0], m.message)
        f.run(2.0, quality='single')                             # a later outage does not stop it
        self.assertEqual(m.state, 'running')

    def test_heading_from_the_drive_to_the_start(self):
        """Driving 3 m straight (by hand) to the start gives the mission its heading at once."""
        m = self.mode()
        f = Feed(m, 1.1, -4.0)
        f.run(1.0)
        self.recorded(m, f)
        for _ in range(60):                                      # 3 m north at 0.5 m/s
            f.y += 0.05
            f.odom[0] += 0.05                                    # odometry: its own frame, x ahead
            f.step()
        self.assertTrue(m.run(f.t)[0])
        f.run(0.3)
        mi = m.runner.mission
        self.assertTrue(mi.est.heading_known)
        self.assertIn('heading known from the drive to the start', [e for _, e in mi.log])
        self.assertAlmostEqual(math.degrees(mi.est.pose()[2]), 90.0, delta=3.0)

    def test_stop_and_lost_page_pause_and_run_continues(self):
        m = self.mode()
        f = Feed(m)
        f.run(1.0)
        self.recorded(m, f)
        self.assertTrue(m.run(f.t)[0])
        f.run(0.5)
        self.assertEqual(m.state, 'running')
        m.stop('STOP pressed')
        self.assertEqual(m.state, 'paused')
        self.assertEqual(m.on_scan([], f.t), (0.0, 0.0))
        self.assertTrue(m.run(f.t)[0])                           # continue
        self.assertEqual(m.state, 'running')
        # the page stops polling (the rover's own signals keep coming): pause
        f.t += 1.5
        m.on_estop(False, f.t)
        self.assertTrue(m.check(f.t))
        self.assertEqual(m.state, 'paused')
        self.assertIn('web page', m.status()['reason'])
        f.run(0.3)
        self.assertTrue(m.run(f.t)[0])
        self.assertEqual(m.state, 'running')
        # editing the route is not allowed while it runs
        self.assertFalse(m.add_waypoint(f.t)[0])
        self.assertFalse(m.clear_waypoints()[0])
        self.assertFalse(m.load_route('x')[0])
        # start over makes a new mission
        old = m.runner
        m.stop()
        self.assertTrue(m.run(f.t, restart=True)[0])
        self.assertIsNot(m.runner, old)

    def test_estop_pauses_and_stays_paused(self):
        m = self.mode()
        f = Feed(m)
        f.run(1.0)
        self.recorded(m, f)
        m.run(f.t)
        f.run(0.5)
        m.on_estop(True, f.t)
        self.assertEqual(m.state, 'paused')
        f.run(0.5)                                               # released (Feed sends False)
        self.assertEqual(m.state, 'paused')
        self.assertTrue(m.run(f.t)[0])

    def test_status_and_view(self):
        m = self.mode()
        f = Feed(m)
        f.run(1.0)
        self.recorded(m, f, 3)
        st = m.status()
        json.dumps(st)
        v = st['view']
        self.assertEqual(len(v['waypoints']), 6)
        self.assertEqual(len(v['rows']), 4)
        self.assertEqual(sum(1 for leg in v['legs'] if leg['type'] == 'alley'), 3)
        self.assertAlmostEqual(v['to_start'], 1.0, places=1)
        self.assertEqual(st['summary']['alleys'], 3)

    def test_web_api(self):
        import threading
        import urllib.request
        m = self.mode()
        f = Feed(m)
        f.run(1.0)
        web = VineyardWeb(m, threading.Lock(), lambda: f.t, port=0).start()
        port = web.httpd.server_address[1]

        def call(path, body=None):
            data = None if body is None else json.dumps(body).encode()
            req = urllib.request.Request(f'http://127.0.0.1:{port}{path}', data=data,
                                         headers={'Content-Type': 'application/json'})
            with urllib.request.urlopen(req, timeout=2) as r:
                return json.loads(r.read())
        try:
            self.assertEqual(call('/state?peek=1')['state'], 'recording')
            self.assertTrue(call('/waypoint/add', {})['ok'])
            self.assertFalse(call('/route/save', {'name': 'x'})['ok'])   # nothing to save yet
            self.assertTrue(call('/waypoint/undo', {})['ok'])            # cancels the averaging
            self.recorded(m, f)
            self.assertTrue(call('/route/save', {'name': 'two alleys'})['ok'])
            self.assertEqual(call('/routes')['routes'][0]['name'], 'two alleys')
            self.assertTrue(call('/run', {})['ok'])
            self.assertTrue(call('/stop', {'reason': 'test'})['ok'])
            self.assertEqual(m.state, 'paused')
            self.assertFalse(call('/answer', {'choice': 'detour'})['ok'])  # nothing asked
        finally:
            web.stop()


@unittest.skipUnless(HAVE_SIM, 'vineyard_sim not on the path (PYTHONPATH=../vineyard_sim)')
class RecordedRouteInSimTest(unittest.TestCase):
    """Record the waypoints in the simulator (the rover is put at each alley end, as if driven
    there), drive back to the start, and run the whole route, as from the web page."""

    def setUp(self):
        from vineyard_nav.evaluate import alley_frame, make_sim
        self.alley_frame = alley_frame
        # the rover's LiDAR: Mid-70 on the front right corner (it only looks ahead)
        self.sim = make_sim(11, rows=4, length=15.0, lidar='mid70')
        self.sim.p['lidar_mount'] = (0.3, -0.3)
        self.sim.reset()
        self.mode = VineyardMode(route_dir=tempfile.mkdtemp())
        self.last = {'odom': None, 'gps': None, 'scan': None}

    def tick(self, on_scan=None):
        from vineyard_nav.row_detect import scan_to_points
        sim, m, last = self.sim, self.mode, self.last
        sim.step(0.02)
        t = sim.t
        m.heartbeat(t)                                  # the page is open
        m.on_estop(sim.estop, t)
        if sim.last_odom and sim.last_odom[0] != last['odom']:
            last['odom'] = sim.last_odom[0]
            m.on_odom(*sim.last_odom[1:], t)
        g = sim.last_gps
        if g and g['fix'] and g['t'] != last['gps']:
            last['gps'] = g['t']
            m.on_gps(g['lat'], g['lon'], g['quality'], t)
        if m.check(t):
            sim.set_cmd(0.0, 0.0)
        s = sim.last_scan
        if s and s['t'] != last['scan']:
            last['scan'] = s['t']
            lid = sim.lidar
            v, w = m.on_scan(scan_to_points(s['ranges'], lid.angle_min, lid.increment, lid.mount_x,
                                            mount_y=lid.mount_y), t)
            if m.navigating:
                sim.set_cmd(v, w, 'vineyard')
            if on_scan:
                on_scan()

    def record(self):
        sim, m = self.sim, self.mode
        start = (sim.x, sim.y, sim.yaw)
        for k in range(len(sim.world.rows) - 1):
            (ax, ay), (ux, uy), L = self.alley_frame(sim.world, k)
            ends = [(ax, ay), (ax + L * ux, ay + L * uy)]
            for x, y in (ends if k % 2 == 0 else ends[::-1]):
                sim.x, sim.y = x, y
                for _ in range(10):
                    self.tick()
                self.assertTrue(m.add_waypoint(sim.t)[0])
                while m.averaging:
                    self.tick()
        self.assertTrue(m.save_route('sim')[0])
        sim.x, sim.y, sim.yaw = start                     # driven back to the start
        for _ in range(30):
            self.tick()

    def drive(self, until=None, max_time=1500.0, on_scan=None):
        end = self.sim.t + max_time
        while self.sim.t < end and self.mode.state not in ('done', 'failed'):
            self.tick(on_scan)
            if until and until():
                return

    def check_done(self, alleys=3):
        m, r = self.mode, self.mode.runner
        self.assertEqual(m.state, 'done', (m.message, r.mission.log[-4:] if r.mission else None))
        self.assertEqual(r.mission.alleys_done, alleys)
        self.assertEqual(self.sim.collisions, 0, self.sim.last_collision)

    def test_whole_recorded_route(self):
        self.record()
        self.assertEqual(len(self.mode.waypoints), 6)
        self.assertTrue(self.mode.run(self.sim.t)[0])
        self.drive()
        self.check_done()
        self.assertIn('start: already in front of alley 1', [e for _, e in self.mode.runner.mission.log])

    def test_stop_at_the_row_end_then_continue(self):
        """STOP right before the end of alley 1, 30 s standing, Run navigation continues: the rows
        are then behind the LiDAR's view, which must not count as 'lost the rows'."""
        self.record()
        m = self.mode
        m.run(self.sim.t)

        def near_end():
            mi = m.runner.mission
            if mi is None or mi.phase != 'alley' or mi.leg_i != 0 or not mi.est.has_position:
                return False
            along, _, length = alley_position(mi.legs[0], *mi.est.pose()[:2], mi.headland_offset)
            return along > length - 0.4
        self.drive(until=near_end)
        m.stop('STOP pressed')
        self.assertEqual(m.state, 'paused')
        t_stop = self.sim.t
        while self.sim.t < t_stop + 30.0:
            self.tick()
        self.assertTrue(m.run(self.sim.t)[0])
        self.drive()
        self.check_done()

    def test_stop_next_to_a_box_in_the_headland_then_continue(self):
        """STOP during a headland turn right beside a box, 20 s standing, continue. The Mid-70
        no longer sees the box (it is beside the rover): the turn's map must still have it."""
        self.record()
        m = self.mode
        legs, w = m.plan[1]['legs'], self.sim.world
        a, b = legs[0]['to'], legs[2]['from']                 # exit of alley 1, entry of alley 2
        (ax, ay), (bx, by) = [to_local(p['lat'], p['lon'], w.lat0, w.lon0) for p in (a, b)]
        _, (ux, uy), _ = self.alley_frame(w, 0)
        box = ((ax + bx) / 2 + 0.4 * ux, (ay + by) / 2 + 0.4 * uy)
        w.add(*box, 0.3, 'obstacle')
        m.run(self.sim.t)

        def beside_box():                                    # close, and out of the LiDAR's cone
            mi, sim = m.runner.mission, self.sim
            if mi is None or mi.phase != 'turn':
                return False
            bearing = math.atan2(box[1] - sim.y, box[0] - sim.x) - sim.yaw
            return (math.hypot(sim.x - box[0], sim.y - box[1]) < 1.5
                    and abs(math.atan2(math.sin(bearing), math.cos(bearing))) > math.radians(60))
        self.drive(until=beside_box)
        self.assertEqual(m.runner.mission.phase, 'turn', 'never stopped beside the box')
        m.stop('STOP pressed')
        t_stop = self.sim.t
        while self.sim.t < t_stop + 20.0:
            self.tick()
        self.assertTrue(m.run(self.sim.t)[0])
        self.drive()
        self.check_done()

    def test_blocked_alley_operator_says_go_around(self):
        self.record()
        (ax, ay), (ux, uy), L = self.alley_frame(self.sim.world, 1)
        nx, ny = -uy, ux
        # a person in alley 2, a bit off the centre line: there is room to pass on one side
        self.sim.world.add(ax + 7.0 * ux + 0.35 * nx, ay + 7.0 * uy + 0.35 * ny, 0.25, 'obstacle')
        m = self.mode
        m.run(self.sim.t)
        self.drive(until=lambda: 'question' in m.status(with_view=False))
        q = m.status(with_view=False)['question']
        self.assertEqual(q['alley'], 2)
        self.assertIn('detour', q['options'], q['text'])
        self.assertTrue(m.answer('detour')[0])
        self.drive()
        self.check_done()


@unittest.skipUnless(HAVE_SIM, 'vineyard_sim not on the path (PYTHONPATH=../vineyard_sim)')
class ParkingLotTest(RecordedRouteInSimTest):
    """No vineyard: an open parking lot with a line of parked cars beside lane 1 and nothing else.
    Three lanes recorded as waypoint pairs (6 m apart); it must drive all of them by GPS where
    there are no rows, stop for a person, and reach every waypoint."""

    # the vineyard tests of the base class don't apply here
    test_whole_recorded_route = test_stop_at_the_row_end_then_continue = None
    test_stop_next_to_a_box_in_the_headland_then_continue = test_blocked_alley_operator_says_go_around = None

    LANES = [((0.0, 2.0), (0.0, 22.0)), ((6.0, 22.0), (6.0, 2.0)), ((12.0, 2.0), (12.0, 22.0))]

    def setUp(self):
        from vineyard_sim.sim import Simulation
        from vineyard_sim.world import Room
        cars = [(-2.2, y, 0.45) for y in [6.0 + 0.8 * i for i in range(12)]]     # parked cars, left of lane 1
        self.sim = Simulation(Room(boxes=cars, name='parking lot'), seed=3, lidar='mid70',
                              lidar_mount=(0.3, -0.3), start=(0.0, -1.0, math.pi / 2))
        self.mode = VineyardMode(route_dir=tempfile.mkdtemp())
        self.last = {'odom': None, 'gps': None, 'scan': None}

    def record(self):
        sim, m = self.sim, self.mode
        start = (sim.x, sim.y, sim.yaw)
        for lane in self.LANES:
            for x, y in lane:
                sim.x, sim.y = x, y
                for _ in range(10):
                    self.tick()
                self.assertTrue(m.add_waypoint(sim.t)[0])
                while m.averaging:
                    self.tick()
        sim.x, sim.y, sim.yaw = start
        for _ in range(30):
            self.tick()

    def test_no_blind_heading_drive_after_driving_to_the_start(self):
        """The operator drives the last 5 m to the start by hand: the route starts without the
        straight 'finding the heading' drive."""
        self.record()
        m, sim = self.mode, self.sim
        sim.x, sim.y, sim.yaw = 0.0, -6.0, math.pi / 2
        while sim.y < -1.0:                                      # by hand, straight north
            sim.set_cmd(0.25, 0.0, 'keyboard')
            self.tick()
        for _ in range(50):
            sim.set_cmd(0.0, 0.0, 'keyboard')
            self.tick()
        self.assertTrue(m.run(sim.t)[0], m.message)
        self.drive()
        self.check_done()
        log = [e for _, e in m.runner.mission.log]
        self.assertIn('heading known from the drive to the start', log)
        self.assertNotIn('start: finding the heading (driving straight with GPS)', log)

    def test_drives_every_lane_without_rows(self):
        self.record()
        m, sim = self.mode, self.sim
        person = (6.0, 12.0)
        sim.world.add(*person, 0.25, 'obstacle')
        closest = [1e9] * 6
        pts = [p for lane in self.LANES for p in lane]
        state = {}

        def watch():
            for i, (x, y) in enumerate(pts):
                closest[i] = min(closest[i], math.hypot(sim.x - x, sim.y - y))
            f = m.runner.mission.follower if m.runner and m.runner.mission else None
            if f and f.state == 'blocked' and f.obstacles.blocked_for(sim.t) > 8 and 'gone' not in state:
                state['gone'] = sim.world.remove_obstacle_near(*person)    # the person walks off
            if f and f.state == 'gps_lane':
                state['gps_lane'] = True
        self.assertTrue(m.run(sim.t)[0])
        self.drive(on_scan=watch)
        self.check_done()
        self.assertTrue(state.get('gps_lane'))
        self.assertTrue(state.get('gone'), 'never stopped for the person')
        for i, d in enumerate(closest):
            self.assertLess(d, 0.3, f'waypoint {i + 1} missed by {d:.2f} m')


if __name__ == '__main__':
    unittest.main()
