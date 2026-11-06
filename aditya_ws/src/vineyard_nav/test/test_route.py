"""Plain-Python tests (no ROS needed):  cd aditya_ws/src/vineyard_nav && python3 -m unittest discover test"""
import math
import random
import unittest

from vineyard_nav.geo import to_latlon, to_local
from vineyard_nav.route import RouteError, plan_route
from vineyard_nav.vineyard_file import build_spec

LAT0, LON0 = 50.04565, 10.22114


def spec_from_local(rows, name='t'):
    """rows: [(ax, ay, bx, by)] in metres -> vineyard spec"""
    out = []
    for i, (ax, ay, bx, by) in enumerate(rows):
        a, b = to_latlon(ax, ay, LAT0, LON0), to_latlon(bx, by, LAT0, LON0)
        out.append({'id': i + 1, 'a': {'lat': a[0], 'lon': a[1]}, 'b': {'lat': b[0], 'lon': b[1]}})
    return {'name': name, 'origin': {'lat': LAT0, 'lon': LON0}, 'rows': out}


def grid(n=4, length=30.0, spacing=2.2, heading=0.0):
    h = math.radians(heading)
    ux, uy, rx, ry = math.sin(h), math.cos(h), math.cos(h), -math.sin(h)
    return [(i * spacing * rx, i * spacing * ry, i * spacing * rx + length * ux, i * spacing * ry + length * uy)
            for i in range(n)]


def alley_legs(route):
    return [leg for leg in route['legs'] if leg['type'] == 'alley']


class RouteTest(unittest.TestCase):
    def test_snake_order_and_entry_points(self):
        route = plan_route(spec_from_local(grid()))        # rows at x = 0, 2.2, 4.4, 6.6, north
        legs = alley_legs(route)
        self.assertEqual([leg['alley'] for leg in legs], [1, 2, 3])
        self.assertEqual([leg['direction'] for leg in legs], ['A->B', 'B->A', 'A->B'])
        first = legs[0]
        self.assertAlmostEqual(first['from']['x'], 1.1, places=2)     # middle of the alley
        self.assertAlmostEqual(first['from']['y'], -2.0, places=2)    # headland_offset before A
        self.assertAlmostEqual(first['to']['y'], 32.0, places=2)
        self.assertEqual([leg['type'] for leg in route['legs']], ['alley', 'turn', 'alley', 'turn', 'alley'])
        self.assertEqual(route['legs'][1]['side'], 'B')
        self.assertAlmostEqual(route['legs'][1]['length'], 2.2, places=2)
        self.assertEqual(route['row_bearing'], 0.0)

    def test_same_route_for_shuffled_and_flipped_rows(self):
        rows = grid(5, heading=37.0)
        ref = plan_route(spec_from_local(rows))
        rng = random.Random(4)
        messy = [(bx, by, ax, ay) if rng.random() < 0.5 else (ax, ay, bx, by) for ax, ay, bx, by in rows]
        rng.shuffle(messy)
        route = plan_route(spec_from_local(messy))

        def segments(r):   # the driving direction may differ: compare the alleys, not the order
            return sorted(tuple(sorted(((round(leg['from']['x'], 2), round(leg['from']['y'], 2)),
                                        (round(leg['to']['x'], 2), round(leg['to']['y'], 2)))))
                          for leg in alley_legs(r))
        self.assertEqual(segments(ref), segments(route))

    def test_staggered_row_ends_use_the_outermost(self):
        rows = grid(2)
        rows[1] = (2.2, -3.0, 2.2, 30.0)  # second row starts 3 m earlier
        legs = alley_legs(plan_route(spec_from_local(rows)))
        self.assertAlmostEqual(legs[0]['from']['y'], -5.0, places=2)

    def test_narrow_alley_skipped(self):
        rows = grid(4)
        rows[2] = (3.0, 0.0, 3.0, 30.0)   # alleys 0.8 m and 1.4 m wide around it
        route = plan_route(spec_from_local(rows))
        self.assertEqual([leg['alley'] for leg in alley_legs(route)], [1, 3])
        self.assertEqual(route['summary']['skipped'], 1)
        self.assertTrue(route['warnings'])

    def test_start_near_far_corner_reverses_route(self):
        spec = spec_from_local(grid())
        route = plan_route(spec, start=(8.0, 35.0))         # near the B end of the last alley
        legs = alley_legs(route)
        self.assertEqual(route['legs'][0]['type'], 'approach')
        self.assertEqual([leg['alley'] for leg in legs], [3, 2, 1])
        self.assertEqual(legs[0]['direction'], 'B->A')

    def test_outer_lanes(self):
        route = plan_route(spec_from_local(grid(3)), include_outer=True)
        legs = alley_legs(route)
        self.assertEqual(len(legs), 4)
        self.assertAlmostEqual(legs[0]['from']['x'], -1.1, places=2)
        self.assertAlmostEqual(legs[-1]['from']['x'], 4.4 + 1.1, places=2)

    def test_errors(self):
        with self.assertRaises(RouteError):
            plan_route(spec_from_local(grid(1)))
        rows = grid(3)
        rows[1] = (0.1, 0.0, 0.1, 30.0)   # recorded twice
        with self.assertRaises(RouteError):
            plan_route(spec_from_local(rows))
        rows = grid(3)
        rows[2] = (4.4, 0.0, 20.0, 10.0)  # wrong B point
        with self.assertRaises(RouteError):
            plan_route(spec_from_local(rows))

    def test_route_points_have_gps(self):
        leg = alley_legs(plan_route(spec_from_local(grid())))[0]
        x, y = to_local(leg['from']['lat'], leg['from']['lon'], LAT0, LON0)
        self.assertAlmostEqual(x, leg['from']['x'], places=2)
        self.assertAlmostEqual(y, leg['from']['y'], places=2)


class RecorderFileTest(unittest.TestCase):
    def test_end_offset_moves_ends_inwards(self):
        a = to_latlon(0.0, -1.5, LAT0, LON0)
        b = to_latlon(0.0, 31.5, LAT0, LON0)
        spec = build_spec('x', [(a, b)], end_offset=1.5)
        r = spec['rows'][0]
        ax, ay = to_local(r['a']['lat'], r['a']['lon'], spec['origin']['lat'], spec['origin']['lon'])
        bx, by = to_local(r['b']['lat'], r['b']['lon'], spec['origin']['lat'], spec['origin']['lon'])
        self.assertAlmostEqual(by - ay, 30.0, places=2)
        with self.assertRaises(ValueError):
            build_spec('x', [(a, a)])


class SimulatorFormatTest(unittest.TestCase):
    def test_simulator_vineyard_plans(self):
        try:
            from vineyard_sim.world import generate_spec
        except ImportError:
            self.skipTest('vineyard_sim not on the path')
        route = plan_route(generate_spec(rows=8, heading=30.0))
        self.assertEqual(route['summary']['alleys'], 7)
        self.assertAlmostEqual(route['row_bearing'], 30.0, places=1)


if __name__ == '__main__':
    unittest.main()
