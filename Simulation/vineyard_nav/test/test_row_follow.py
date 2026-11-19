"""Row detection and following.  cd Simulation/vineyard_nav && PYTHONPATH=../vineyard_sim python3 -m unittest discover test"""
import math
import random
import unittest

from vineyard_nav.row_detect import RowDetector, scan_to_points
from vineyard_nav.row_follow import RowFollower


def row_points(offset=0.0, heading_deg=0.0, width=2.2, spacing=0.5, sides=('l', 'r'), noise=0.02, seed=1):
    """Synthetic trunk points for a rover `offset` m left of centre, pointing heading_deg left of the rows."""
    rng = random.Random(seed)
    h = math.radians(heading_deg)
    pts = []
    for side, c in (('l', width / 2), ('r', -width / 2)):
        if side not in sides:
            continue
        s = -1.0
        while s < 6.0:
            # point on the row in alley coordinates, then into the rover frame
            ax, ay = s, c - offset + rng.gauss(0, noise)
            pts.append((math.cos(h) * ax + math.sin(h) * ay, -math.sin(h) * ax + math.cos(h) * ay))
            s += spacing
    return pts


class DetectorTest(unittest.TestCase):
    def test_offset_and_heading(self):
        for off, hd in ((0.0, 0.0), (0.3, 0.0), (-0.4, 8.0), (0.2, -15.0)):
            est = RowDetector().update(row_points(off, hd))
            self.assertEqual(est.seen, 'both')
            self.assertAlmostEqual(est.offset, off, delta=0.05)
            self.assertAlmostEqual(math.degrees(est.heading), hd, delta=1.5)
            self.assertAlmostEqual(est.width, 2.2, delta=0.1)

    def test_one_row_only(self):
        est = RowDetector().update(row_points(0.2, 0.0, sides=('r',)))
        self.assertEqual(est.seen, 'right')
        self.assertAlmostEqual(est.offset, 0.2, delta=0.05)

    def test_obstacle_in_alley_is_ignored(self):
        pts = row_points(0.0, 0.0) + [(3.0 + 0.05 * i, 0.1 * (i % 3)) for i in range(15)]
        est = RowDetector().update(pts)
        self.assertAlmostEqual(est.offset, 0.0, delta=0.05)

    def test_nothing_seen(self):
        self.assertEqual(RowDetector().update([]).seen, 'none')

    def test_row_end(self):
        det = RowDetector()
        det.update(row_points())
        est = det.update([p for p in row_points() if p[0] < 0.0])
        self.assertTrue(det.row_ended(est))

    def test_scan_to_points(self):
        pts = scan_to_points([1.0, float('inf'), 2.0], -math.pi / 2, math.pi / 2, mount_x=0.3)
        self.assertEqual(len(pts), 2)
        self.assertAlmostEqual(pts[0][0], 0.3)
        self.assertAlmostEqual(pts[0][1], -1.0)
        self.assertAlmostEqual(pts[1][0], 0.3)
        self.assertAlmostEqual(pts[1][1], 2.0)


class FollowerTest(unittest.TestCase):
    def test_steers_towards_centre(self):
        v, w = RowFollower().step(row_points(0.3), 0.0)      # rover left of centre -> turn right
        self.assertGreater(v, 0)
        self.assertLess(w, 0)
        v, w = RowFollower().step(row_points(-0.3), 0.0)
        self.assertGreater(w, 0)

    def test_lost_after_timeout(self):
        f = RowFollower()
        f.step(row_points(), 0.0)
        f.step([], 1.0)
        self.assertEqual(f.state, 'searching')
        self.assertEqual(f.step([], 2.0), (0.0, 0.0))
        self.assertEqual(f.state, 'lost')


class ClosedLoopTest(unittest.TestCase):
    """The follower driving the simulated rover through a whole alley."""

    def setUp(self):
        try:
            import vineyard_sim  # noqa: F401
        except ImportError:
            self.skipTest('vineyard_sim not on the path (PYTHONPATH=../vineyard_sim)')
        from vineyard_nav.evaluate import make_sim, run_alley
        self.make_sim, self.run_alley = make_sim, run_alley

    def drive(self, seed, **kw):
        sim = self.make_sim(seed, length=15.0, **kw)
        return self.run_alley(sim, RowFollower(RowDetector()))

    def check(self, r, max_error):
        self.assertEqual(r['end_state'], 'row_end', r)
        self.assertTrue(r['completed'], r)
        self.assertEqual(r['collisions'], 0, r)
        self.assertLess(r['max_error'], max_error, r)
        self.assertLess(r['along_end'], 2.0, r)          # stops soon after the row ends

    def test_normal_vineyard(self):
        for seed in (1, 2):
            self.check(self.drive(seed), 0.08)

    def test_crooked_start(self):
        # the Mid-70 (70° cone) sees its own far row late when starting 20° off: 25 cm
        import os
        self.check(self.drive(3, offset=-0.5, angle=-20),
                   0.25 if os.environ.get('VINEYARD_LIDAR') == 'mid70' else 0.2)

    def test_sparse_rows(self):
        self.check(self.drive(4, layout={'leaves_per_metre': 0, 'missing_vine_prob': 0.5}), 0.08)


if __name__ == '__main__':
    unittest.main()
