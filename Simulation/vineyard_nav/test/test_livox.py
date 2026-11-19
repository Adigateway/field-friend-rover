"""Livox Mid-70 point cloud -> LaserScan (livox_to_scan.cloud_to_ranges), no ROS needed."""
import math
import unittest

from vineyard_nav.livox_to_scan import cloud_to_ranges


class LivoxToScanTest(unittest.TestCase):
    def test_trunk_ahead_at_trunk_height(self):
        a0, inc, r = cloud_to_ranges([(3.0, 0.0, 0.0)], mount_height=0.6)    # 0.6 m above ground
        self.assertAlmostEqual(a0, -math.radians(35.2), places=6)
        self.assertEqual(len(r), 176)
        i = int((0.0 - a0) / inc)
        self.assertAlmostEqual(r[i], 3.0)
        self.assertEqual(sum(1 for d in r if math.isfinite(d)), 1)

    def test_ground_and_sky_dropped(self):
        _, _, r = cloud_to_ranges([(3.0, 0.0, -0.6), (3.0, 0.0, 1.5)], mount_height=0.6)
        self.assertTrue(all(math.isinf(d) for d in r))

    def test_nearest_point_per_direction_wins(self):
        _, _, r = cloud_to_ranges([(5.0, 1.0, 0.0), (2.0, 0.4, 0.0)], mount_height=0.6)
        self.assertAlmostEqual(min(r), math.hypot(2.0, 0.4))
        self.assertEqual(sum(1 for d in r if math.isfinite(d)), 1)

    def test_outside_the_cone_dropped(self):
        _, _, r = cloud_to_ranges([(0.5, 2.0, 0.0), (-1.0, 0.0, 0.0)], mount_height=0.6)
        self.assertTrue(all(math.isinf(d) for d in r))

    def test_tilted_down_lidar(self):
        # tilted 10° down: a level point 3 m ahead at sensor height appears higher in its frame
        p = math.radians(10)
        x, z = 3.0 * math.cos(p), 3.0 * math.sin(p)
        _, _, r = cloud_to_ranges([(x, 0.0, z)], mount_height=0.6, pitch_deg=10.0)
        self.assertAlmostEqual(min(r), 3.0, places=6)


if __name__ == '__main__':
    unittest.main()
