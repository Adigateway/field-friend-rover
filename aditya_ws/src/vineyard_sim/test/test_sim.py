"""Plain-Python tests (no ROS needed):  python3 -m pytest test/   or   python3 -m unittest discover test"""
import math
import random
import unittest

from vineyard_sim.geo import to_latlon, to_local
from vineyard_sim.sensors import GpsModel, Lidar
from vineyard_sim.sim import Simulation
from vineyard_sim.world import Vineyard, generate_spec


def small_world(**kw):
    return Vineyard(generate_spec(rows=3, length=20.0, row_spacing=2.2, **kw), seed=1)


class GeoTest(unittest.TestCase):
    def test_round_trip(self):
        lat, lon = to_latlon(37.5, -12.25, 50.0, 10.0)
        x, y = to_local(lat, lon, 50.0, 10.0)
        self.assertAlmostEqual(x, 37.5, places=6)
        self.assertAlmostEqual(y, -12.25, places=6)


class WorldTest(unittest.TestCase):
    def test_rows_heading_and_spacing(self):
        w = small_world(heading=90.0)        # rows run east, next rows to the south
        ax, ay, bx, by = w.rows[0]
        self.assertAlmostEqual(bx - ax, 20.0, places=2)
        self.assertAlmostEqual(by - ay, 0.0, places=2)
        self.assertAlmostEqual(w.rows[1][1] - ay, -2.2, places=2)

    def test_raycast_matches_brute_force(self):
        w = small_world()
        rng = random.Random(3)
        for _ in range(300):
            ox, oy, a = rng.uniform(-3, 8), rng.uniform(-3, 23), rng.uniform(-math.pi, math.pi)
            d, _ = w.raycast(ox, oy, a, 12.0)
            dx, dy = math.cos(a), math.sin(a)
            best = None
            for o in w.objects:
                ocx, ocy = o[0] - ox, o[1] - oy
                tca = ocx * dx + ocy * dy
                d2 = ocx * ocx + ocy * ocy - tca * tca
                if d2 <= o[2] ** 2:
                    t = tca - math.sqrt(o[2] ** 2 - d2)
                    if 0 <= t < 12.0 and (best is None or t < best):
                        best = t
            if best is None:
                self.assertIsNone(d)
            else:
                self.assertAlmostEqual(d, best, places=9)

    def test_wires_make_the_row_a_wall(self):
        spec = generate_spec(rows=2, length=20.0)
        spec['layout'] = {'missing_vine_prob': 1.0}      # no vines at all, only posts + wires
        w = Vineyard(spec, seed=1)
        self.assertEqual(w.collides(0.2, 8.0, math.pi / 2, 1.0, 0.6), 'wire')
        self.assertIsNone(w.collides(1.1, 8.0, math.pi / 2, 1.0, 0.6))

    def test_collision_and_obstacles(self):
        w = small_world()
        ax, ay = w.rows[0][0], w.rows[0][1]
        self.assertEqual(w.collides(ax, ay, 0.0, 1.0, 0.6), 'post')       # on the end post
        self.assertIsNone(w.collides(ax + 1.1, ay + 10, math.pi / 2, 1.0, 0.6))  # mid-alley
        w.add(ax + 1.1, ay + 10, 0.25, 'obstacle')
        self.assertEqual(w.collides(ax + 1.1, ay + 10, math.pi / 2, 1.0, 0.6), 'obstacle')
        self.assertTrue(w.remove_obstacle_near(ax + 1.1, ay + 10))
        self.assertIsNone(w.collides(ax + 1.1, ay + 10, math.pi / 2, 1.0, 0.6))


class SensorTest(unittest.TestCase):
    def test_lidar_sees_both_rows_from_alley(self):
        w = small_world(heading=90.0)       # rows along x; alley 1 at y = -1.1
        ranges = Lidar(random.Random(1), leaf_hit_prob=0.0, dropout=0.0, noise=0.0).scan(
            w, 10.0, -1.1, 0.0)
        left = ranges[270]                   # beam at +90° (angle_min = -180°)
        right = ranges[90]                   # beam at -90°
        for d in (left, right):
            self.assertTrue(d == float('inf') or 0.9 < d < 12)
        finite = [d for d in ranges if d != float('inf')]
        self.assertGreater(len(finite), 40)   # thin trunks: many beams pass between them

    def test_gps_rtk_degrades_under_canopy(self):
        g = GpsModel(random.Random(2), 'rtk')
        errs = [math.hypot(*g.sample(0, 0, 0.0, 0.2)[:2]) for _ in range(200)]
        self.assertLess(max(errs), 0.1)
        for _ in range(500):
            g.sample(0, 0, 1.0, 0.2)
        self.assertEqual(g.quality, 'rtk_float')


class SimulationTest(unittest.TestCase):
    def test_drive_straight_down_alley_without_collision(self):
        sim = Simulation(small_world(), seed=1)
        for _ in range(int(40 / 0.02)):     # 40 s at 0.41 m/s ≈ 16 m
            sim.set_cmd(0.41, 0.0)
            sim.step(0.02)
        self.assertEqual(sim.collisions, 0)
        self.assertGreater(sim.distance, 14.0)
        self.assertGreater(sim.odom.x, 14.0)

    def test_stops_without_commands_and_on_estop(self):
        sim = Simulation(small_world(), seed=1)
        sim.set_cmd(0.4, 0.0)
        for _ in range(100):
            sim.step(0.02)
        self.assertAlmostEqual(sim.v, 0.0)  # cmd timed out after 0.5 s and ramped down
        sim.estop = True
        for _ in range(100):
            sim.set_cmd(0.4, 0.0)
            sim.step(0.02)
        self.assertAlmostEqual(sim.v, 0.0)

    def test_hitting_a_row_counts_a_collision(self):
        sim = Simulation(small_world(), seed=1)
        for _ in range(int(20 / 0.02)):     # into the alley (8 m)
            sim.set_cmd(0.41, 0.0)
            sim.step(0.02)
        for _ in range(100):                # turn 90° towards the row on the left
            sim.set_cmd(0.0, 1.0)
            sim.step(0.0157)
        for _ in range(500):
            sim.set_cmd(0.41, 0.0)
            sim.step(0.02)
        self.assertEqual(sim.collisions, 1)     # pushing against it is still one collision
        self.assertTrue(sim.blocked)

    def test_state_is_json_serialisable(self):
        import json
        sim = Simulation(small_world(), seed=1)
        sim.step(0.2)
        json.dumps(sim.state())
        json.dumps(sim.world.to_json())


if __name__ == '__main__':
    unittest.main()
