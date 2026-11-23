"""Indoor test mode (corridor.py) in a simulated room: two rows of chairs, one side only, a wall,
an obstacle in the way, and the safety checks.
cd Simulation/vineyard_nav && PYTHONPATH=../vineyard_sim python3 -m unittest discover test"""
import math
import unittest

from vineyard_nav.corridor import CorridorRunner
from vineyard_nav.row_detect import scan_to_points

try:
    from vineyard_sim.sim import Simulation
    from vineyard_sim.world import Room
except ImportError:
    Simulation = None

MOUNT = (0.3, -0.3)          # the Mid-70 on the rover's front right corner


def chairs(x0, x1, y, spacing=0.7):
    out, x = [], x0
    while x <= x1 + 1e-9:
        out.append((x, y, 0.22))
        x += spacing
    return out


def room(boxes, walls=()):
    outer = [(-2.0, -3.5, 12.0, -3.5), (-2.0, 3.5, 12.0, 3.5), (-2.0, -3.5, -2.0, 3.5),
             (12.0, -3.5, 12.0, 3.5)]
    return Room(walls=outer + list(walls), boxes=boxes)


def make_sim(world, seed=1):
    return Simulation(world, seed=seed, lidar='mid70', lidar_mount=MOUNT, start=(0.0, 0.0, 0.0))


def drive(sim, runner, max_time=120.0, dt=0.02, on_tick=None, page=True):
    """Feed the runner like the ROS node does; returns the true path and what happened."""
    lid = sim.lidar
    last_scan, last_odom = None, None
    track, modes, notes = [], [], []
    runner.on_estop(False, sim.t)
    sim.step(dt)
    while sim.t < max_time:
        sim.step(dt)
        t = sim.t
        if page:
            runner.heartbeat(t)
        runner.on_estop(sim.estop, t)
        if sim.last_odom and sim.last_odom[0] != last_odom:
            last_odom = sim.last_odom[0]
            runner.on_odom(*sim.last_odom[1:], t)
        if runner.check(t):
            sim.set_cmd(0.0, 0.0, 'corridor')
        if runner.state == 'stopped' and 'started' not in notes:
            if runner.start(t)[0]:
                notes.append('started')
        if sim.last_scan and sim.last_scan['t'] != last_scan:
            last_scan = sim.last_scan['t']
            pts = scan_to_points(sim.last_scan['ranges'], lid.angle_min, lid.increment, lid.mount_x,
                                 mount_y=lid.mount_y)
            v, w = runner.on_scan(pts, t)
            sim.set_cmd(v, w, 'corridor')
            track.append((round(t, 1), sim.x, sim.y, v, w))
            m = runner.follower.mode
            if not modes or modes[-1] != m:
                modes.append(m)
            if on_tick:
                on_tick(sim, runner)
            if runner.state == 'stopped' and 'started' in notes:
                break
    return {'track': track, 'modes': modes, 'reason': runner.reason, 'state': runner.state,
            'collisions': sim.collisions, 'last_collision': sim.last_collision,
            'x': sim.x, 'y': sim.y, 't': sim.t, 'max_v': max((p[3] for p in track), default=0),
            'min_v': min((p[3] for p in track), default=0)}


@unittest.skipIf(Simulation is None, 'vineyard_sim not on the path (PYTHONPATH=../vineyard_sim)')
class CorridorDriveTest(unittest.TestCase):

    def runner(self, **kw):
        kw.setdefault("rover_width", 0.6)
        return CorridorRunner(laser_x=MOUNT[0], laser_y=MOUNT[1], **kw)

    def lateral_error(self, r, x0, x1, centre):
        return max(abs(y - centre) for _, x, y, _, _ in r['track'] if x0 <= x <= x1)

    def test_two_rows_of_chairs(self):
        sim = make_sim(room(chairs(1.5, 7.8, 1.1) + chairs(1.5, 7.8, -1.1)))
        r = drive(sim, self.runner())
        self.assertEqual(r['collisions'], 0, r['last_collision'])
        self.assertIn('end of the row', r['reason'])
        self.assertGreater(r['x'], 6.5)                         # drove down the whole row
        self.assertLess(self.lateral_error(r, 2.5, 7.0, 0.0), 0.15)
        self.assertIn('two sides', r['modes'])
        self.assertLessEqual(r['max_v'], 0.2 + 1e-9)
        self.assertGreaterEqual(r['min_v'], 0.0)               # never backwards

    def test_off_centre_start_and_wider_rows(self):
        sim = make_sim(room(chairs(1.5, 7.8, 1.3) + chairs(1.5, 7.8, -1.3)))
        sim.p['start'] = (0.0, 0.4, math.radians(-10))
        sim.reset()
        r = drive(sim, self.runner())
        self.assertEqual(r['collisions'], 0, r['last_collision'])
        self.assertLess(self.lateral_error(r, 3.5, 7.0, 0.0), 0.15)
        self.assertGreater(r['x'], 6.5)

    def test_one_side_ends_keeps_following_the_other(self):
        sim = make_sim(room(chairs(1.5, 4.3, 1.1) + chairs(1.5, 8.5, -1.1)))
        r = drive(sim, self.runner())
        self.assertEqual(r['collisions'], 0, r['last_collision'])
        self.assertIn('one side (right)', r['modes'])
        self.assertGreater(r['x'], 7.0)
        self.assertLess(self.lateral_error(r, 5.5, 7.5, 0.0), 0.25)   # same distance as before

    def test_follow_a_wall(self):
        sim = make_sim(room([], walls=[(-1.0, -0.8, 8.0, -0.8)]))
        r = drive(sim, self.runner(wall_distance=0.8))
        self.assertEqual(r['collisions'], 0, r['last_collision'])
        self.assertGreater(r['x'], 6.5)
        self.assertLess(self.lateral_error(r, 2.0, 6.5, 0.0), 0.2)    # 0.8 m from the wall

    def test_wall_across_the_end_stops_without_touching(self):
        sim = make_sim(room(chairs(1.5, 7.8, 1.1) + chairs(1.5, 7.8, -1.1), walls=[(9.0, -2.0, 9.0, 2.0)]))
        r = drive(sim, self.runner(), max_time=200)
        self.assertEqual(r['collisions'], 0, r['last_collision'])
        self.assertEqual(r['state'], 'stopped')
        self.assertLess(r['x'], 8.5)

    def test_no_way_round_stops(self):
        box = (4.5, 0.0, 0.3)                  # in the middle of a 2.2 m corridor: no way past
        sim = make_sim(room(chairs(1.5, 9.0, 1.1) + chairs(1.5, 9.0, -1.1) + [box]))
        r = drive(sim, self.runner(), max_time=200)
        self.assertEqual(r['collisions'], 0, r['last_collision'])
        self.assertIn('no way round', r['reason'])
        self.assertLess(r['x'], 3.6)

    def test_obstacle_in_the_way_goes_around(self):
        box = (4.5, 0.4, 0.25)                 # a 3.4 m wide corridor: room for the rover's corners
        sim = make_sim(room(chairs(1.5, 9.0, 1.7) + chairs(1.5, 9.0, -1.7) + [box]))
        r = drive(sim, self.runner(), max_time=200)
        self.assertEqual(r['collisions'], 0, r['last_collision'])
        self.assertIn('detour', r['modes'])
        self.assertGreater(r['x'], 7.5)                          # got past it
        self.assertLessEqual(r['max_v'], 0.2 + 1e-9)


    def test_box_in_the_middle_of_a_3m_corridor_keeps_its_distance(self):
        """The A* plans with the rover's width + safe_distance (not its corner circle), so a
        normal room corridor is wide enough; it never comes closer than ~safe_distance."""
        box = (4.5, 0.0, 0.2)
        sim = make_sim(room(chairs(1.5, 9.0, 1.6) + chairs(1.5, 9.0, -1.6) + [box]))
        closest = [9.0]

        def gap(sim, runner):
            c, s = math.cos(sim.yaw), math.sin(sim.yaw)
            dx, dy = box[0] - sim.x, box[1] - sim.y
            x, y = c * dx + s * dy, -s * dx + c * dy
            d = math.hypot(max(abs(x) - 0.5, 0), max(abs(y) - 0.35, 0)) - box[2]
            closest[0] = min(closest[0], d)
        r = drive(sim, self.runner(rover_width=0.7), max_time=200, on_tick=gap)
        self.assertEqual(r['collisions'], 0, r['last_collision'])
        self.assertIn('detour', r['modes'])
        self.assertGreater(r['x'], 7.5)
        self.assertGreater(closest[0], 0.08)

    def test_wall_at_an_angle_turns_to_line_up(self):
        for wall_y, deg in ((-0.8, -40), (-0.8, -60), (0.8, 50)):
            with self.subTest(wall_y=wall_y, deg=deg):
                sim = make_sim(room([], walls=[(-1.0, wall_y, 9.0, wall_y)]))
                sim.p['start'] = (0.0, 0.0, math.radians(deg))
                sim.reset()
                r = drive(sim, self.runner(rover_width=0.7), max_time=60)
                self.assertEqual(r['collisions'], 0, r['last_collision'])
                self.assertIn('align', r['modes'])
                self.assertGreater(r['x'], 5.0)
                self.assertLess(abs(abs(r['y'] - wall_y) - 0.85), 0.2)    # following it

    def test_close_to_a_wall_steers_away(self):
        """Old guard: anything within the corner circle blocked ALL turning, so close to a wall
        the rover could not steer away and stood still."""
        for wall_y, deg in ((-0.5, 0), (0.5, 10), (-0.45, 10)):
            with self.subTest(wall_y=wall_y, deg=deg):
                sim = make_sim(room([], walls=[(-1.0, wall_y, 9.0, wall_y)]))
                sim.p['start'] = (0.0, 0.0, math.radians(deg))
                sim.reset()
                r = drive(sim, self.runner(rover_width=0.7), max_time=60)
                self.assertEqual(r['collisions'], 0, r['last_collision'])
                self.assertGreater(r['x'], 5.0)

    def test_too_close_to_turn_says_so(self):
        sim = make_sim(room([], walls=[(-1.0, -0.5, 9.0, -0.5)]))    # wall surface 2 cm away
        sim.p['start'] = (0.0, 0.0, math.radians(-10))
        sim.reset()
        r = drive(sim, self.runner(rover_width=0.7), max_time=60)
        self.assertEqual(r['collisions'], 0, r['last_collision'])
        self.assertEqual(r['state'], 'stopped')
        self.assertIn('by hand', r['reason'])


@unittest.skipIf(Simulation is None, 'vineyard_sim not on the path (PYTHONPATH=../vineyard_sim)')
class CorridorSafetyTest(unittest.TestCase):

    def setUp(self):
        self.sim = make_sim(room(chairs(1.5, 9.0, 1.1) + chairs(1.5, 9.0, -1.1)))
        self.runner = CorridorRunner(rover_width=0.6, laser_x=MOUNT[0], laser_y=MOUNT[1])

    def test_stop_button(self):
        def press_stop(sim, runner):
            if sim.t > 10:
                runner.stop()
        r = drive(self.sim, self.runner, on_tick=press_stop)
        self.assertEqual(r['reason'], 'STOP pressed')
        self.assertLess(r['t'], 10.3)
        self.assertEqual(self.runner.on_scan([], self.sim.t), (0.0, 0.0))

    def test_web_page_lost_stops(self):
        state = {}

        def page_closes(sim, runner):
            if sim.t > 8:
                state.setdefault('closed', sim.t)
        lid = self.sim.lidar

        r = drive(self.sim, self.runner, on_tick=page_closes, max_time=8.5)
        self.assertEqual(r['state'], 'running')
        # now without heartbeats: must stop within the timeout
        t_closed = self.sim.t
        last_scan = None
        while self.sim.t < t_closed + 3:
            self.sim.step(0.02)
            self.runner.on_estop(False, self.sim.t)
            self.runner.on_odom(*self.sim.last_odom[1:], self.sim.t)
            if self.runner.check(self.sim.t):
                break
            if self.sim.last_scan['t'] != last_scan:
                last_scan = self.sim.last_scan['t']
                pts = scan_to_points(self.sim.last_scan['ranges'], lid.angle_min, lid.increment,
                                     lid.mount_x, mount_y=lid.mount_y)
                self.runner.on_scan(pts, self.sim.t)
        self.assertEqual(self.runner.state, 'stopped')
        self.assertIn('web page', self.runner.reason)
        self.assertLess(self.sim.t - t_closed, 1.2)

    def test_estop_stops_and_needs_start(self):
        def press(sim, runner):
            if sim.t > 6:
                sim.estop = True
        r = drive(self.sim, self.runner, on_tick=press)
        self.assertEqual(r['reason'], 'e-stop pressed')
        ok, msg = self.runner.start(self.sim.t)
        self.assertFalse(ok)
        self.assertIn('e-stop', msg)

    def test_turning_on_the_spot_is_never_too_slow(self):
        r = self.runner
        r.on_estop(False, 1.0); r.heartbeat(1.0); r.on_odom(0.0, 0.0, 0.0, 1.0); r.on_scan([], 1.0)
        self.assertTrue(r.start(1.0)[0])
        r.follower.step = lambda pts, t, pose: (0.0, 0.2)          # a slow turn on the spot
        self.assertAlmostEqual(r.on_scan([], 1.1)[1], 0.7)
        r.follower.step = lambda pts, t, pose: (0.0, -2.0)         # too fast: capped
        self.assertAlmostEqual(r.on_scan([], 1.2)[1], -1.0)
        r.follower.step = lambda pts, t, pose: (0.15, 0.2)         # driving: unchanged
        self.assertAlmostEqual(r.on_scan([], 1.3)[1], 0.2)
        r.set_spin(0.5)
        r.follower.step = lambda pts, t, pose: (0.0, 0.1)
        self.assertAlmostEqual(r.on_scan([], 1.4)[1], 0.5)

    def test_no_estop_signal_no_start(self):
        r = CorridorRunner()
        r.heartbeat(1.0)
        r.on_odom(0, 0, 0, 1.0)
        r.on_scan([], 1.0)
        ok, msg = r.start(1.0)
        self.assertFalse(ok)
        self.assertIn('e-stop signal', msg)

    def test_lidar_lost_stops(self):
        def unplug(sim, runner):
            if sim.t > 6:
                sim.set_fault('lidar', 'off')
        drive(self.sim, self.runner, on_tick=unplug, max_time=12)
        self.assertEqual(self.runner.state, 'stopped')
        self.assertEqual(self.runner.reason, 'no LiDAR scan')

    def test_person_steps_in_front(self):
        state = {}

        def step_in(sim, runner):
            if sim.t > 8 and 'in' not in state:
                x, y, yaw = sim.x, sim.y, sim.yaw
                state['in'] = sim.world.add(x + 1.0 * math.cos(yaw), y + 1.0 * math.sin(yaw), 0.2,
                                            'obstacle')
                state['t'] = sim.t
        r = drive(self.sim, self.runner, on_tick=step_in, max_time=14)
        self.assertEqual(r['collisions'], 0, r['last_collision'])


if __name__ == '__main__':
    unittest.main()
