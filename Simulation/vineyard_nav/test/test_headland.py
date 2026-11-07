"""Headland turn (step 5): pose estimate, A*, and alley -> turn -> alley in the simulator.
cd Simulation/vineyard_nav && PYTHONPATH=../vineyard_sim python3 -m unittest discover test"""
import math
import unittest

from vineyard_nav.geo import to_latlon
from vineyard_nav.grid_planner import GridMap
from vineyard_nav.localization import PoseEstimator

LAT0, LON0 = 50.04565, 10.22114


class PoseEstimatorTest(unittest.TestCase):
    def test_gps_heading_from_driving_straight(self):
        est = PoseEstimator(LAT0, LON0)
        # odometry thinks it drives along +x, really it drives north from (5, 5)
        for i in range(50):           # after 2 m the heading is known, then the position settles
            d = i * 0.1
            est.update_odom(d, 0.0, 0.0)
            est.update_gps(*to_latlon(5.0, 5.0 + d, LAT0, LON0))
        self.assertTrue(est.heading_known)
        x, y, yaw = est.pose()
        self.assertAlmostEqual(yaw, math.pi / 2, delta=0.05)
        self.assertAlmostEqual(x, 5.0, delta=0.05)
        self.assertAlmostEqual(y, 9.9, delta=0.05)

    def test_rows_fix_heading_and_side_position(self):
        est = PoseEstimator(LAT0, LON0)
        est.update_odom(0.0, 0.0, 1.0)                     # odometry frame is arbitrary
        est.update_gps(*to_latlon(1.0, 4.0, LAT0, LON0))
        for _ in range(30):                                # alley along +y at x = 1.1
            est.update_rows((1.1, -2.0), (1.1, 20.0), offset=0.05, heading=0.0)
        x, y, yaw = est.pose()
        self.assertAlmostEqual(yaw, math.pi / 2, delta=0.01)
        self.assertAlmostEqual(x, 1.05, delta=0.01)        # 5 cm left of the centre (= -x here)
        self.assertAlmostEqual(y, 4.0, delta=0.05)         # along the alley: still from GPS

    def test_row_end_clamps_along_position(self):
        est = PoseEstimator(LAT0, LON0)
        est.update_odom(0.0, 0.0, math.pi / 2)
        est.update_gps(*to_latlon(1.1, 30.0, LAT0, LON0))     # thinks: 30 m along the alley
        est.heading_known = True
        est.constrain_along((1.1, 0.0), (1.1, 44.0), 36.0, 37.2)   # row end says 36-37.2 m
        self.assertAlmostEqual(est.pose()[1], 36.0, places=3)
        est.constrain_along((1.1, 0.0), (1.1, 44.0), 33.0, 34.0)
        self.assertAlmostEqual(est.pose()[1], 34.0, places=3)
        est.constrain_along((1.1, 0.0), (1.1, 44.0), 30.0, 40.0)   # already inside: unchanged
        self.assertAlmostEqual(est.pose()[1], 34.0, places=3)
        self.assertAlmostEqual(est.pose()[0], 1.1, places=3)     # sideways untouched

    def test_plain_gps_only_nudges(self):
        est = PoseEstimator(LAT0, LON0)
        est.update_odom(0.0, 0.0, 0.0)
        est.update_gps(*to_latlon(0.0, 0.0, LAT0, LON0))
        est.update_gps(*to_latlon(1.0, 0.0, LAT0, LON0), rtk=False)   # 1 m off, no RTK
        self.assertLess(est.pose()[0], 0.05)


class AStarTest(unittest.TestCase):
    def headland(self):
        g = GridMap(-4, -6, 7, 2)
        for x in (0.0, 2.2, 4.4):
            g.add_segment(x, 0, x, 2)                      # row ends, rows run north from y = 0
            g.add_point(x, -1.0)                           # guy-wire anchors 1 m out
        return g

    def clearance_along(self, g, path):
        worst = float('inf')
        for (x0, y0), (x1, y1) in zip(path, path[1:]):
            for i in range(21):
                c = g.cell(x0 + (x1 - x0) * i / 20, y0 + (y1 - y0) * i / 20)
                worst = min(worst, g.clearance(c))
        return worst

    def test_path_around_anchors(self):
        g = self.headland()
        path = g.astar((1.1, -0.8), (3.3, -2.0))
        self.assertIsNotNone(path)
        self.assertEqual(path[0], (1.1, -0.8))
        self.assertEqual(path[-1], (3.3, -2.0))
        self.assertGreaterEqual(self.clearance_along(g, path[1:]), 0.5)

    def test_detour_around_box(self):
        g = self.headland()
        for i in range(10):
            g.add_point(1.4 + 0.1 * i, -2.0)
            g.add_point(1.4 + 0.1 * i, -1.6)
        path = g.astar((1.1, -0.8), (3.3, -2.0))
        self.assertIsNotNone(path)
        self.assertGreaterEqual(self.clearance_along(g, path[1:-1]), 0.5)

    def test_no_path_when_walled_off(self):
        g = self.headland()
        for i in range(110):
            g.add_point(-4 + 0.1 * i, -1.6)               # a wall across the whole headland
        self.assertIsNone(g.astar((1.1, -0.8), (3.3, -2.5)))


class ClosedLoopTurnTest(unittest.TestCase):
    """Alley 1 -> headland turn -> alley 2 with the simulated rover."""

    def setUp(self):
        try:
            import vineyard_sim  # noqa: F401
        except ImportError:
            self.skipTest('vineyard_sim not on the path (PYTHONPATH=../vineyard_sim)')
        from vineyard_nav.evaluate import make_sim, run_two_alleys
        self.make_sim, self.run = make_sim, run_two_alleys

    def check(self, r):
        self.assertTrue(r['completed'], r['phases'])
        self.assertEqual(r['collisions'], 0, r['last_collision'])
        self.assertLess(r['heading_error_at_turn_end'], 6.0)
        self.assertLess(r['turn_time'], 40.0)

    def test_plain_turn(self):
        self.check(self.run(self.make_sim(1, length=15.0)))

    def test_box_on_the_way(self):
        self.check(self.run(self.make_sim(2, length=15.0), obstacle=(0.0, 0.3)))

    def test_tractor_in_headland_without_rtk(self):
        self.check(self.run(self.make_sim(3, length=15.0, gps='single'), obstacle=(2.2, 1.0)))


if __name__ == '__main__':
    unittest.main()
