"""Whole-route mission (step 6): it must keep switching alley -> turn -> alley ... until done.
cd Simulation/vineyard_nav && PYTHONPATH=../vineyard_sim python3 -m unittest discover test"""
import math
import random
import unittest

from vineyard_nav.runner import MissionRunner
from vineyard_nav.route import plan_route

try:
    from vineyard_sim.world import generate_spec
except ImportError:
    generate_spec = None


@unittest.skipIf(generate_spec is None, 'vineyard_sim not on the path (PYTHONPATH=../vineyard_sim)')
class RunnerCommandsTest(unittest.TestCase):
    """Operator commands and safety, without driving."""

    def runner(self):
        return MissionRunner(generate_spec(rows=4, length=15.0))

    def test_start_waits_for_gps_then_runs(self):
        r = self.runner()
        self.assertTrue(r.start()[0])
        self.assertEqual(r.state, 'waiting_gps')
        r.on_odom(0.0, 0.0, 0.0, 0.0)
        r.on_gps(50.04565, 10.22114, True, 0.1)
        self.assertEqual(r.state, 'running')
        self.assertIsNotNone(r.mission)

    def test_estop_pauses_and_needs_resume(self):
        r = self.runner()
        r.start()
        r.on_odom(0.0, 0.0, 0.0, 0.0)
        r.on_gps(50.04565, 10.22114, True, 0.1)
        r.on_estop(True, 0.2)
        self.assertEqual(r.state, 'paused')
        self.assertEqual(r.on_scan([], 0.3), (0.0, 0.0))
        self.assertFalse(r.resume()[0])              # still pressed
        r.on_estop(False, 0.4)
        self.assertEqual(r.state, 'paused')          # releasing alone doesn't drive on
        self.assertTrue(r.resume()[0])
        self.assertEqual(r.state, 'running')

    def test_no_odometry_means_no_driving(self):
        r = self.runner()
        r.start()
        r.on_odom(0.0, 0.0, 0.0, 0.0)
        r.on_gps(50.04565, 10.22114, True, 0.1)
        self.assertEqual(r.on_scan([], 2.0), (0.0, 0.0))
        self.assertEqual(r.status()['sensor_problem'], 'no odometry')

    def test_scan_watchdog(self):
        r = self.runner()
        r.start()
        r.on_odom(0.0, 0.0, 0.0, 0.0)
        r.on_gps(50.04565, 10.22114, True, 0.1)
        r.on_scan([], 0.1)
        self.assertFalse(r.check_sensors(0.3))
        self.assertTrue(r.check_sensors(1.0))


class WholeRouteTest(unittest.TestCase):
    """The simulated rover driving a whole small vineyard (5 rows x 15 m = 4 alleys)."""

    def setUp(self):
        if generate_spec is None:
            self.skipTest('vineyard_sim not on the path (PYTHONPATH=../vineyard_sim)')
        from vineyard_nav.evaluate import alley_frame, expected_modes, make_sim, run_mission
        self.make_sim, self.run_mission, self.expected = make_sim, run_mission, expected_modes
        self.alley_frame = alley_frame

    def check(self, r, approach=False):
        self.assertEqual(r['state'], 'done', (r['reason'], r['events'][-3:]))
        self.assertEqual(r['alleys_done'], r['alleys'])
        self.assertEqual(r['modes'], self.expected(r['alleys'], approach), r['modes'])
        self.assertEqual(r['collisions'], 0, r['last_collision'])
        self.assertLess(r['worst_alley_error'], 0.15)

    def sim(self, seed, **kw):
        return self.make_sim(seed, rows=5, length=15.0, **kw)

    def test_whole_vineyard(self):
        self.check(self.run_mission(self.sim(1)))

    def test_whole_vineyard_without_rtk(self):
        self.check(self.run_mission(self.sim(2, gps='single')))

    def test_start_anywhere(self):
        sim = self.sim(3)
        a = sim.world.rows[0]
        L = math.hypot(a[2] - a[0], a[3] - a[1])
        ux, uy = (a[2] - a[0]) / L, (a[3] - a[1]) / L
        rng = random.Random(3)
        x, y = a[0] - 6.0 * ux + 4.0 * uy, a[1] - 6.0 * uy - 4.0 * ux     # 6 m out, off to the side
        sim.p['start'] = (x, y, rng.uniform(-math.pi, math.pi))
        sim.reset()
        self.check(self.run_mission(sim), approach=True)

    def test_estop_in_the_middle(self):
        sim = self.sim(4)
        log = {}

        def press_and_release(sim, runner):
            if 'pressed' not in log and sim.t > 40:
                sim.estop, log['pressed'] = True, sim.t
            elif 'pressed' in log and 'released' not in log and sim.t > log['pressed'] + 5:
                sim.estop, log['released'] = False, sim.t
            elif 'released' in log and 'resumed' not in log and runner.state == 'paused':
                runner.resume()
                log['resumed'] = sim.t
        r = self.run_mission(sim, on_tick=press_and_release)
        self.assertIn('resumed', log)
        self.check(r)

    def test_person_in_an_alley_and_box_in_the_headland(self):
        sim = self.sim(5)
        (ax, ay), (ux, uy), _ = self.alley_frame(sim.world, 1)    # alley 2: person at 7 m
        person = (ax + 7.0 * ux, ay + 7.0 * uy)
        sim.world.add(*person, 0.25, 'obstacle')
        a0, a1 = sim.world.rows[1], sim.world.rows[2]             # box between alleys 2 and 3, A end
        n0 = math.hypot(a0[2] - a0[0], a0[3] - a0[1])
        vx, vy = (a0[2] - a0[0]) / n0, (a0[3] - a0[1]) / n0
        sim.world.add(a1[0] - 3.0 * vx, a1[1] - 3.0 * vy, 0.3, 'obstacle')
        state = {}

        def person_walks_off(sim, runner):
            if runner.mission is None:
                return
            f = runner.mission.follower
            if runner.mission.phase == 'alley' and f.state == 'blocked' and f.obstacles.blocked_for(sim.t) > 8:
                if sim.world.remove_obstacle_near(*person):
                    state['waited'] = True
        r = self.run_mission(sim, on_tick=person_walks_off)
        self.assertTrue(state.get('waited'))
        self.check(r)

    def test_failure_then_retry(self):
        sim = self.sim(6)
        (ax, ay), (ux, uy), _ = self.alley_frame(sim.world, 0)
        box = (ax + 6.0 * ux, ay + 6.0 * uy)
        sim.world.add(*box, 0.3, 'obstacle')                         # never moves on its own
        r = self.run_mission(sim, detour='off')     # (with 'ask' it waits for the operator instead)
        self.assertEqual(r['state'], 'failed')
        self.assertIn('blocked', r['reason'])
        # someone moves the box and presses resume: it must carry on and finish the route
        from vineyard_nav.evaluate import continue_mission
        sim.world.remove_obstacle_near(*box)
        self.check(continue_mission(sim, r['runner']))

    def test_outer_lanes(self):
        r = self.run_mission(self.sim(7), include_outer=True)
        self.check(r, approach=True)        # the route starts with the outer lane: drive there first
        self.assertEqual(r['alleys'], 6)


class RouteForMissionTest(unittest.TestCase):
    def test_route_alleys_alternate_direction(self):
        if generate_spec is None:
            self.skipTest('vineyard_sim not on the path')
        route = plan_route(generate_spec(rows=5, length=15.0))
        dirs = [leg['direction'] for leg in route['legs'] if leg['type'] == 'alley']
        self.assertEqual(dirs, ['A->B', 'B->A', 'A->B', 'B->A'])


if __name__ == '__main__':
    unittest.main()
