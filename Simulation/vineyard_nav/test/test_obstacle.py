"""Obstacle stop (step 4).  cd Simulation/vineyard_nav && PYTHONPATH=../vineyard_sim python3 -m unittest discover test"""
import math
import unittest

from vineyard_nav.obstacle import ObstacleCheck
from vineyard_nav.row_detect import RowDetector
from vineyard_nav.row_follow import RowFollower

try:
    from test_row_follow import row_points
except ImportError:  # run from another directory
    from test.test_row_follow import row_points


def blob(x, y, n=5):
    return [(x + 0.02 * i, y) for i in range(n)]


class ObstacleCheckTest(unittest.TestCase):
    def test_clear_alley(self):
        o = ObstacleCheck()
        for t in range(5):
            self.assertEqual(o.update(row_points(), t * 0.1), 1.0)

    def test_needs_two_scans_then_slows_then_stops(self):
        o = ObstacleCheck()
        self.assertEqual(o.update(blob(2.5, 0.0), 0.0), 1.0)          # first sighting: not yet
        f = o.update(blob(2.5, 0.0), 0.1)                             # 2 m ahead of the front
        self.assertTrue(0.3 < f < 1.0)
        self.assertEqual(o.update(blob(0.9, 0.0), 0.2), 0.0)          # 0.4 m ahead: stop
        self.assertTrue(o.blocked)

    def test_waits_until_clear_for_a_while(self):
        o = ObstacleCheck(clear_time=2.0)
        o.update(blob(0.9, 0.0), 0.0)
        o.update(blob(0.9, 0.0), 0.1)
        self.assertEqual(o.update([], 1.0), 0.0)                      # gone, but only 0.9 s
        self.assertEqual(o.update([], 2.2), 1.0)                      # clear for 2.1 s: go

    def test_path_covers_rover_when_off_centre(self):
        o = ObstacleCheck()
        # rover 0.5 m right of the centre (centre line at y = +0.5): obstacle straight ahead
        o.update(blob(1.0, -0.1), 0.0, centre=0.5)
        self.assertEqual(o.update(blob(1.0, -0.1), 0.1, centre=0.5), 0.0)

    def test_point_beside_path_ignored(self):
        o = ObstacleCheck()
        for t in range(3):
            self.assertEqual(o.update(blob(1.0, 0.6), t * 0.1), 1.0)


class FollowerObstacleTest(unittest.TestCase):
    def test_follower_stops_and_reports(self):
        f = RowFollower()
        f.step(row_points() + blob(0.9, 0.0), 0.0)
        v, w = f.step(row_points() + blob(0.9, 0.0), 0.1)
        self.assertEqual((v, w), (0.0, 0.0))
        self.assertEqual(f.state, 'blocked')
        self.assertIn('obstacle_distance', f.status())

    def test_gives_up(self):
        f = RowFollower(give_up_after=5.0)
        for i in range(70):
            f.step(row_points() + blob(0.9, 0.0), i * 0.1)
        self.assertEqual(f.state, 'stuck')
        self.assertEqual(f.step(row_points(), 8.0), (0.0, 0.0))     # stays stopped


class ClosedLoopObstacleTest(unittest.TestCase):
    """The simulated rover meeting obstacles in the alley."""

    def setUp(self):
        try:
            import vineyard_sim  # noqa: F401
        except ImportError:
            self.skipTest('vineyard_sim not on the path (PYTHONPATH=../vineyard_sim)')
        from vineyard_nav.evaluate import alley_frame, make_sim, run_alley
        self.alley_frame, self.make_sim, self.run_alley = alley_frame, make_sim, run_alley

    def put(self, sim, along, side, r):
        """Obstacle `along` m into alley 1, `side` m left of its centre."""
        (ax, ay), (ux, uy), _ = self.alley_frame(sim.world, 0)
        x, y = ax + along * ux - side * uy, ay + along * uy + side * ux
        sim.world.add(x, y, r, 'obstacle')
        return x, y

    def front_gap(self, sim, x, y, r):
        """Free space between the rover's front and the obstacle, along the rover's heading."""
        return (x - sim.x) * math.cos(sim.yaw) + (y - sim.y) * math.sin(sim.yaw) - r - 0.5

    def test_stops_then_drives_on_when_removed(self):
        sim = self.make_sim(1, length=15.0)
        x, y = self.put(sim, 8.0, 0.0, 0.2)
        f = RowFollower(RowDetector())
        r = self.run_alley(sim, f, stop_states=('blocked',))
        self.assertEqual(r['end_state'], 'blocked')
        self.assertEqual(sim.collisions, 0)
        self.assertTrue(0.1 < self.front_gap(sim, x, y, 0.2) < 0.9, self.front_gap(sim, x, y, 0.2))

        def remove_after_3s(sim, f):
            if f.obstacles.blocked_for(sim.t) > 3.0:
                sim.world.remove_obstacle_near(x, y)
        r = self.run_alley(sim, f, on_scan=remove_after_3s)
        self.assertEqual(r['end_state'], 'row_end', r)
        self.assertEqual(sim.collisions, 0)

    def test_stops_for_obstacle_off_centre(self):
        sim = self.make_sim(2, length=15.0)
        x, y = self.put(sim, 8.0, -0.4, 0.15)        # 0.4 m right of centre: still in the rover's way
        f = RowFollower(RowDetector())
        r = self.run_alley(sim, f, stop_states=('blocked', 'row_end', 'lost'))
        self.assertEqual(r['end_state'], 'blocked')
        self.assertEqual(sim.collisions, 0)

    def test_passes_thing_close_to_the_vines(self):
        sim = self.make_sim(3, length=15.0)
        self.put(sim, 8.0, 0.8, 0.08)                 # in the leaves zone, clear of the rover
        r = self.run_alley(sim, RowFollower(RowDetector()))
        self.assertEqual(r['end_state'], 'row_end', r)
        self.assertEqual(sim.collisions, 0)
        self.assertNotIn('blocked', r['states'])

    def test_gives_up_if_never_cleared(self):
        sim = self.make_sim(4, length=15.0)
        self.put(sim, 6.0, 0.0, 0.25)
        r = self.run_alley(sim, RowFollower(RowDetector(), give_up_after=10.0))
        self.assertEqual(r['end_state'], 'stuck')
        self.assertEqual(sim.collisions, 0)


if __name__ == '__main__':
    unittest.main()
